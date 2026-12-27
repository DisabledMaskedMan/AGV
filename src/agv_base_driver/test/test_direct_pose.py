"""Direct-coordinate monitor and read transport behavior without hardware."""
import importlib.util
import json
from pathlib import Path
import pytest
from agv_base_driver.FirstAutoTestV8.second_box_supervisor import Supervisor


def test_monitor_holds_coordinate_and_recovers_without_rewriting_age():
    class Guard:
        def heartbeat(self,token,data):return {'armed':True,'selected':{'3d':True}}
        def abort(self,reason):raise AssertionError(reason)
    supervisor=Supervisor(Guard(),None,'token',map_id='map',session='s',version=1,
        start_pose=[0,0,0],clock=lambda:10.,direct_pose=True)
    pose=dict(received=1.,acquisition=.01,valid=True,binding_invalidated=False,map_id='map',
        reference_point='controller_table_0x100',x=.8,y=0.)
    dynamic=dict(received=10.,enabled=True,fault=False,evaluation_valid=True,mode='dynamic',
        map_id='map',session_id='s',box_index=2,target_version=1,phase='loading',
        remaining_distance=.2,effective_max_x=1.72,target_x=1.,target_y=0.,holding_pose=True)
    assert supervisor.step(pose,dynamic)['x']==.8
    assert supervisor.step(dict(pose,valid=False,received=10.),dynamic)['x']==.8
    assert supervisor.last_pose['received']==1.
    assert supervisor.step(dict(pose,x=.9,received=10.),dynamic)['x']==.9


def test_pose_read_only_requests_0x100():
    path=Path(__file__).resolve().parents[2]/'mid360_obstacle_avoidance/scripts/mid360_dynamic_input.py'
    spec=importlib.util.spec_from_file_location('pose_adapter_test',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    class Socket:
        def __init__(self,value):self.sent=[];self.value=value
        def send(self,payload):self.sent.append(json.loads(payload))
        def settimeout(self,value):pass
        def recv(self):return json.dumps({'cmd':'table_reads_result','data':[{'address':'100','value':self.value}]})
    ws=Socket([1.,2.,.3])
    assert module.read_sample(ws)=={'x':1.,'y':2.,'yaw':.3}
    assert len(ws.sent)==1 and ws.sent[0]['reads']==[{'address':'100','len':12,'type':'float','cmd':'read'}]
    with pytest.raises(ValueError):module.read_sample(Socket([1.,float('nan'),0.]))


@pytest.mark.parametrize('arguments',[
    ['--motion-compensation','on'],['--motion-compensation','shadow'],
    ['--motion-start','immediate'],['--motion-input','native']])
def test_entry_rejects_legacy_compensation_before_connecting(arguments):
    from agv_base_driver.FirstAutoTestV8.second_box_test import main
    with pytest.raises(SystemExit) as exc:main(arguments)
    assert exc.value.code==2
