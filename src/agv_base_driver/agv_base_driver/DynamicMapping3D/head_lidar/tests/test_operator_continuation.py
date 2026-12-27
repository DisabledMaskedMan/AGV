"""Explicit continuation must preserve the original return-to-S references."""
import pytest
from DynamicMapping3D.head_lidar.tests.legacy_continuation import (
    controller_factory,read_reference,run_exit_continuation)
from DynamicMapping3D.head_lidar.motion import run_motion_trip
from DynamicMapping3D.head_lidar.tests.test_mapping_integration import SimulationIO
from DynamicMapping3D.head_lidar.tests.test_motion import motion_world,Journal


def continued(world):
    reference={'front_wall_m':1.2,'wheel_origin':{'x':0.,'y':0.,'yaw':0.}}
    tracking={'target_left_m':1.05,'width_m':2.1,'acquired_progress_m':.1}
    last={'wheel_pose':{'x':.3,'y':0.,'yaw':0.}}
    base=controller_factory(reference,tracking,last,'interrupted_test')
    class SimContinued(SimulationIO,base): pass
    return SimContinued(world)


def test_operator_continuation_returns_to_original_s(motion_world):
    motion_world.x=.3;motion_world.gap_finished=True
    c=continued(motion_world);confirmations=[]
    run_motion_trip(c,lambda:{},lambda:confirmations.append(motion_world.x),Journal())
    assert len(confirmations)==1 and confirmations[0]>.6
    assert c.line.x==0 and c.reference_anchor==(0.,1.2)
    assert c.side.target==1.05 and c.side.acquired_progress==.1
    assert c.completed_legs==['mapping_s_to_a','mapping_a_to_s']
    assert abs(motion_world.x)<.011 and motion_world.speed==0


def test_operator_continuation_rejects_moved_vehicle(motion_world):
    motion_world.x=.7
    c=continued(motion_world)
    with pytest.raises(RuntimeError,match='停车后位姿明显变化'):
        run_motion_trip(c,lambda:{},lambda:pytest.fail('unexpected exit'),Journal())
    assert not any(speed for _,speed,_ in c.commands)
    assert motion_world.speed==0


@pytest.mark.parametrize('entry',[1,-1])
def test_exit_continuation_preserves_original_s_and_handles_exit_mismatch(motion_world,entry):
    from dataclasses import replace
    world=motion_world;world.entry=entry;world.x=entry*.3;world.gap_finished=True
    reference={'front_wall_m':1.2,'wheel_origin':{'x':0.,'y':0.,'yaw':0.}}
    tracking={'target_left_m':1.05,'width_m':2.1,'acquired_progress_m':.4}
    last={'wheel_pose':{'x':world.x,'y':0.,'yaw':0.}}
    base=controller_factory(reference,tracking,last,'saved_entry','exit')
    class SimExit(SimulationIO,base): pass
    c=SimExit(world);reader=c.snapshot_reader
    def outside():
        snap=reader()
        snap['walls']=replace(snap['walls'],valid=False,reason='width_or_parallel_mismatch')
        return snap
    c.snapshot_reader=outside
    returned=run_exit_continuation(c,lambda:{},lambda:pytest.fail('already confirmed'),Journal())
    assert returned['target_wall_m']==1.2 and abs(world.x)<.011
    assert c.line.x==0 and c.reference_anchor==(0.,1.2)
    assert c.completed_legs==['mapping_s_to_a','mapping_a_to_s']
    assert c.side.state=='OUTSIDE_STRAIGHT'
    assert any(speed for _,speed,_ in c.commands)
    assert all(speed*entry<0 for _,speed,_ in c.commands if speed)
    assert world.speed==0 and c.command_ws is None and c._command_thread is None


def test_exit_continuation_moved_vehicle_never_receives_nonzero(motion_world):
    motion_world.x=.7
    base=controller_factory({'front_wall_m':1.2,'wheel_origin':{'x':0.,'y':0.,'yaw':0.}},
        {'target_left_m':1.05,'width_m':2.1,'acquired_progress_m':.1},
        {'wheel_pose':{'x':.3,'y':0.,'yaw':0.}},'saved_entry','exit')
    class SimExit(SimulationIO,base): pass
    c=SimExit(motion_world)
    with pytest.raises(RuntimeError,match='停车后位姿明显变化'):
        run_exit_continuation(c,lambda:{},lambda:None,Journal())
    assert not any(speed for _,speed,_ in c.commands)


@pytest.mark.parametrize('completed,allowed',[
    ([],False),(['mapping_s_to_a'],True),
    (['mapping_s_to_a','mapping_a_to_s'],False)])
def test_exit_reference_requires_actual_completed_entry(tmp_path,completed,allowed):
    import json
    (tmp_path/'manifest.json').write_text('{}')
    rows=[{'event':'head_motion_start_reference'},
          {'event':'head_mapping_state','target_left_m':1.05},{'kind':'control'}]
    rows += [{'event':'mapping_segment_completed','segment_name':n} for n in completed]
    (tmp_path/'timeline.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    if allowed: assert read_reference(tmp_path,'exit')
    else:
        with pytest.raises(ValueError,match='completed segments'): read_reference(tmp_path,'exit')
