"""No live interfaces: prove TABLE source, frame guards and old-session rejection."""
from types import SimpleNamespace
import copy
import json
import pytest

from DynamicMapping3D.head_lidar import pose_source
from DynamicMapping3D.head_lidar.map_handoff import MapHandoff
from DynamicMapping3D.head_lidar.map_session import Session
from DynamicMapping3D.head_lidar.tests.test_map_handoff import make_case


class TableSocket:
    def __init__(self): self.sent=[]
    def send(self,value):
        data=json.loads(value)
        assert data['command']=='get'
        assert all(row['address']=='100' for row in data['reads'])
        self.sent.append(data)
    def settimeout(self,value): pass
    def recv(self):
        return json.dumps({'cmd':'table_reads_result','code':0,
                          'data':[{'address':'100','value':[10.,20.,.3]}]})


def device(tmp_path):
    class Device(MapHandoff):
        def _status(self): return dict(statuCode=self.mode,pos={'mapname':self.map})
        def _safe(self,status): pass
        def stopped(self): return not self.moving
        def current(self): return dict(name=self.map,localization_dimension='3d')
    d=Device();d.ws=TableSocket();d.s=Session();d.s.head_mapping={'pose_epoch':0}
    d.cfg=dict(anchor_position_span_m=.02,anchor_yaw_span_deg=.5,session=str(tmp_path/'s.json'),sample_interval_s=.1)
    d.mapping_config={'map_switch_timeout_s':.1};d.map='global';d.mode=6;d.moving=False
    return d


def test_guard_reads_only_100_and_static_values_are_valid(tmp_path,monkeypatch):
    from FirstAutoTestV8 import table_api
    monkeypatch.setattr(table_api,'read_wheel_pose_from_ws',lambda *a,**k:pytest.fail('0x60 requested'))
    d=device(tmp_path);g=d._pose_guard();assert g['source']=='controller_table_0x100'
    assert d._same_pose(g)['pose']==[10.,20.,.3]
    assert len(d.ws.sent)==2


def test_same_frame_motion_and_source_changes_are_rejected(tmp_path,monkeypatch):
    d=device(tmp_path);g=d._pose_guard()
    monkeypatch.setattr(pose_source,'read_pose',lambda ws:dict(x=11.,y=20.,yaw=.3))
    with pytest.raises(RuntimeError,match='离开'):d._same_pose(g)
    d.map='local'
    with pytest.raises(RuntimeError,match='阶段'):d._same_pose(g)
    legacy=dict(pose=[10.,20.,.3],boot_id=g['boot_id'])
    with pytest.raises(RuntimeError,match='旧会话'):d._same_pose(legacy)


def test_init_era_is_new_even_if_map_name_is_unchanged(tmp_path):
    d=device(tmp_path);old=d._pose_guard();d._advance_pose_frame('initialized')
    assert d.s.head_mapping['transition_guard']['independently_verified'] is False
    with pytest.raises(RuntimeError,match='阶段'):d._same_pose(old)
    new=d._pose_guard();d._same_pose(new)


def test_map_transition_wait_never_compares_old_coordinates(tmp_path):
    d=device(tmp_path);d.map='local'
    d._pose_guard=lambda:pytest.fail('must not compare transition coordinates')
    assert d._wait_target_ready('local')['name']=='local'
    d.moving=True
    with pytest.raises(RuntimeError,match='停稳'):d._wait_target_ready('local')


def test_guard_rejects_status_frame_change_during_read(tmp_path):
    d=device(tmp_path)
    values=iter([dict(statuCode=6,pos={'mapname':'old'}),dict(statuCode=6,pos={'mapname':'new'})])
    d._status=lambda:next(values)
    with pytest.raises(RuntimeError,match='阶段变化'):d._pose_guard()


def test_old_session_remains_readable_but_service_blocks_before_hardware(tmp_path):
    from DynamicMapping3D.head_lidar.service import run_operation,MappingOperationError
    flow,hw,clock,cfg=make_case(tmp_path);flow.create_map()
    del flow.s.head_mapping['pose_policy'];flow.save()
    assert Session.load(cfg['session']).head_mapping.get('pose_policy') is None
    with pytest.raises(MappingOperationError,match='旧会话'):
        run_operation(cfg,'switch-map',hardware_factory=lambda *a,**k:pytest.fail('opened device'))


def test_entry_observation_and_startup_have_no_raw_odometry_reader():
    import ast
    from pathlib import Path
    from DynamicMapping3D.head_lidar import main,startup,map_handoff
    for module in (main,startup,map_handoff):
        tree=ast.parse(Path(module.__file__).read_text(encoding='utf8'))
        assert not any(isinstance(n,ast.Name) and n.id=='read_wheel_pose_from_ws' for n in ast.walk(tree))


def test_finished_motion_readers_close_before_map_coordinate_changes(monkeypatch):
    from DynamicMapping3D.head_lidar.hardware import HeadHardware
    events=[]
    hw=HeadHardware.__new__(HeadHardware)
    hw.wheel=SimpleNamespace(close_pose_sampling=lambda:events.append('close_pose'))
    hw.front_capture=SimpleNamespace(close=lambda:events.append('close_scan'))
    monkeypatch.setattr(MapHandoff,'finish_mapping',lambda self:events.append('stop_mapping'))
    hw.finish_mapping()
    assert events==['close_pose','close_scan','stop_mapping'] and hw.front_capture is None


def test_transition_monitor_remembers_motion_even_after_feedback_returns_to_zero():
    import threading
    import time
    from DynamicMapping3D.head_lidar.transition_guard import StandstillMonitor
    moving=threading.Event()
    def read():
        return dict(movement=int(moving.is_set()),agvSpeed=dict(x=0,t=0))
    with pytest.raises(RuntimeError,match='状态检查失败'):
        with StandstillMonitor('fake',lambda s:None,reader=read,interval=.001) as monitor:
            moving.set()
            deadline=time.monotonic()+1.5
            while monitor.error is None and time.monotonic()<deadline:time.sleep(.001)
            assert monitor.error is not None
            moving.clear()
    assert not monitor.thread.is_alive()


@pytest.mark.parametrize('fault',['timeout','missing_speed','fault_code'])
def test_transition_monitor_startup_rejects_untrusted_status(fault):
    from DynamicMapping3D.head_lidar.transition_guard import StandstillMonitor
    def read():
        if fault=='timeout':raise TimeoutError('no status')
        return dict(movement=0,agvSpeed={} if fault=='missing_speed' else dict(x=0,t=0))
    def safe(status):
        if fault=='fault_code':raise RuntimeError('emergency')
    with pytest.raises(RuntimeError):
        with StandstillMonitor('fake',safe,reader=read,interval=.001):
            pytest.fail('unsafe status accepted')
