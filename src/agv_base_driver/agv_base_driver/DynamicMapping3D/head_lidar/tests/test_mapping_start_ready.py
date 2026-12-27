from types import SimpleNamespace
import pytest
from DynamicMapping3D.head_lidar.map_handoff import MapHandoff


class Device(MapHandoff):
    def __init__(self):
        self.t=0.;self.moving=False;self.fault=False;self.stuck=False;self.stale=False
        self.cfg=dict(anchor_timeout_s=15.,anchor_position_span_m=.02,
                      anchor_yaw_span_deg=.5,stable_samples=3,sample_interval_s=.1)
        self.s=SimpleNamespace(local_map='new',global_map='old')
        self.log=SimpleNamespace(say=lambda *a:None,record_event=lambda *a,**k:None)
        self.client=SimpleNamespace(snapshot=lambda:dict(pose6d=[self.snapshot_x(),0,0,0,0,0]))
        self._handoff_clock=lambda:self.t
        self._handoff_sleep=self.sleep
    def sleep(self,dt):self.t+=dt
    def x(self):return 1.2157 if self.stuck or self.t<6 else -.0002
    def snapshot_x(self):return -.0002 if self.t>=6 else 0.
    def _status(self):
        return dict(statuCode=5,inbuildmap=self.t>=3,
                    pos=dict(mapname='old' if self.stale else ('building' if self.stuck or self.t<6 else '')))
    def _safe(self,status):
        if self.fault:raise RuntimeError('fault')
    def stopped(self):return not self.moving
    def _pose_guard(self):
        return dict(pose=[self.x(),0,0],frame=dict(epoch=0,mode=5,map_name='mapping:new'))


def test_delayed_reset_after_building_does_not_capture_old_origin():
    d=Device();r=d._wait_mapping_ready(lambda:None)
    assert d.t>=7 and r['pose'][0]==-.0002


def test_stale_global_map_name_is_accepted_only_inside_building_epoch():
    d=Device();d.stale=True;r=d._wait_mapping_ready(lambda:None)
    assert r['frame']['map_name']=='mapping:new'


def test_mapping_marker_never_finishes_times_out():
    d=Device();d.stuck=True
    with pytest.raises(TimeoutError):d._wait_mapping_ready(lambda:None)


@pytest.mark.parametrize('fault',['moving','fault'])
def test_motion_and_fault_are_not_hidden_by_mapping_wait(fault):
    d=Device();setattr(d,fault,True)
    with pytest.raises(RuntimeError):d._wait_mapping_ready(lambda:None)


def test_disagreement_between_table_and_3d_pose_never_releases():
    d=Device();d.client.snapshot=lambda:dict(pose6d=[20,0,0,0,0,0])
    with pytest.raises(TimeoutError):d._wait_mapping_ready(lambda:None)
