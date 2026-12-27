"""Synthetic clouds + real detector in a private ROS domain, never the AGV."""
import concurrent.futures
import sys
import time
from pathlib import Path
import pytest
from mid360_dashboard.obstacle_ros import DynamicTask
from mid360_obstacle_avoidance.msg import VehiclePoseInput
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'mid360_obstacle_avoidance/test'))
from test_obstacle_node import detector,line


@pytest.mark.parametrize('detector',[dict(enable_web_editor=True,detection_enabled_on_start=False,
    dynamic_roi_geometry_verified=True,dynamic_roi_pose_semantics_verified=True)],indirect=True)
def test_prepare_all_six_while_detection_off_and_rotated_local_target(detector):
    h,statuses,_=detector
    pub=h.ros_node.create_publisher(VehiclePoseInput,'/mid360_obstacle_avoidance/vehicle_pose',1)
    pose=VehiclePoseInput(source_id='loading-test',map_id='6:test',reference_point='controller_table_0x100',
        x=9.8,y=0.,yaw=0.,valid=True,localization_state=6)
    pose.header.frame_id='controller_map'
    pool=concurrent.futures.ThreadPoolExecutor(max_workers=1);adapter=None
    def run(fn):
        future=pool.submit(fn);deadline=time.monotonic()+12
        while not future.done() and time.monotonic()<deadline:
            pose.sequence+=1;pub.publish(pose);h.send(line(2.8));time.sleep(.025)
        assert future.done(),'prepared operation timed out'
        return future.result()
    try:
        for box in (1,2,3,4,5,6,2):
            adapter=DynamicTask()
            rotated=box==2 and pose.map_id=='6:local-rotated'
            spec=dict(box_index=box,point18=[2.,9.,1.57079632679] if rotated else [9.,0.,0.],
                point20=[2.,10.,1.57079632679] if rotated else [10.,0.,0.],map_id=pose.map_id,phase='loading')
            run(lambda:adapter.prepare('loading-'+str(pose.sequence),spec))
            run(adapter.enable_prepared)
            assert h.detection_states[-1].data is False and not statuses[-1].stop_required
            state=adapter.snapshot()
            assert not state['fault'] and state['map_id']==pose.map_id
            assert state['mode']==('fixed' if box%2 else 'dynamic')
            if box%2==0:assert state['remaining_distance']==pytest.approx(.2,abs=1e-8)
            h.set_enabled(True);pose.sequence+=1;pub.publish(pose);h.send(line(2.8))
            h.wait(lambda:adapter.snapshot().get('evaluation_valid'))
            assert h.detection_states[-1].data is True
            h.set_enabled(False);run(adapter.disable_prepared);adapter.close(True);adapter=None
            assert h.detection_states[-1].data is False
            if box==6:
                pose.map_id='6:local-rotated';pose.x=2.;pose.y=9.8;pose.yaw=1.57079632679
    finally:
        if adapter:adapter.close(False)
        pool.shutdown(wait=True)
        h.ros_node.destroy_publisher(pub)
