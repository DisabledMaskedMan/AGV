"""Real detector + lazy adapter in a separate ROS domain; no controller commands."""
import concurrent.futures
import math
import sys
import time
from pathlib import Path

import pytest
from mid360_dashboard.obstacle_ros import DynamicTask
from mid360_obstacle_avoidance.msg import VehiclePoseInput

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'mid360_obstacle_avoidance/test'))
from test_obstacle_node import detector, line


@pytest.mark.parametrize('detector', [{'enable_web_editor':True,
    'dynamic_roi_geometry_verified':True,'dynamic_roi_pose_semantics_verified':True}],indirect=True)
def test_real_adapter_direct_pose_and_cloud(detector):
    h,statuses,_=detector
    node=h.ros_node
    pub=node.create_publisher(VehiclePoseInput,'/mid360_obstacle_avoidance/vehicle_pose',1)
    pose=VehiclePoseInput(source_id='facade-test',map_id='6:test',reference_point='controller_table_0x100',
                          x=9.8,y=0.,yaw=0.,valid=True,localization_state=6)
    pose.header.frame_id='controller_map'
    pool=concurrent.futures.ThreadPoolExecutor(max_workers=1)
    adapter=DynamicTask()
    def tick():
        pose.sequence+=1
        pub.publish(pose)
    def run(fn):
        future=pool.submit(fn)
        until=time.monotonic()+10
        while not future.done() and time.monotonic()<until:
            tick();h.send(line(2.8));time.sleep(.025)
        assert future.done(),'adapter operation timed out'
        return future.result()
    spec=dict(box_index=2,point18=[9.,0.,0.],point20=[10.,0.,0.],map_id='6:test',phase='loading')
    try:
        run(lambda:adapter.prepare('facade-first',spec))
        run(adapter.enable)
        assert adapter.snapshot()['direct_pose']
        for hz in (24,50):
            for x in (9.5,9.9,10.,10.1,9.8):
                pose.x=x;tick();time.sleep(1/hz)
                expected=min(2.205,1.52+10-x)
                h.wait(lambda:abs(adapter.snapshot().get('effective_max_x',0)-expected)<1e-6)
                assert adapter.snapshot()['effective_max_x']==pytest.approx(expected)
        tick();h.send(line(1.6))
        assert statuses[-1].obstacle_detected and statuses[-1].stop_required
        tick();h.send(line(1.9))
        assert not statuses[-1].obstacle_detected
        # Coordinate timeout holds the box; status-timer repeats cannot renew cloud age.
        before=adapter.snapshot()['effective_max_x']
        time.sleep(.65)
        h.wait(lambda:adapter.snapshot().get('holding_pose'), timeout=2)
        held=adapter.snapshot()
        assert held['holding_pose'] and held['effective_max_x']==before
        # The 5Hz observer may first see the final cloud up to one tick later.
        h.wait(lambda:adapter.snapshot()['detection']['age_s']>.5, timeout=2)
        age=adapter.snapshot()['detection']['age_s']
        time.sleep(.25)
        assert adapter.snapshot()['detection']['age_s']>age+.2
        pose.x=10.05;tick()
        h.wait(lambda:abs(adapter.snapshot().get('effective_max_x',0)-1.47)<1e-6)
        tick();h.send(line(1.6))
        assert not statuses[-1].obstacle_detected
        run(lambda:adapter.set_phase('return'))
        assert adapter.snapshot()['effective_max_x']==pytest.approx(3.)
        run(adapter.disable)
        adapter.close(True)
        # A second task cannot inherit the first task's coordinates.
        adapter=DynamicTask()
        spec['point20']=[11.,0.,0.]
        run(lambda:adapter.prepare('facade-second',spec))
        run(adapter.enable)
        assert adapter.snapshot()['session_id']=='facade-second'
        assert adapter.snapshot()['effective_max_x']==pytest.approx(2.205)
        run(adapter.disable)
    finally:
        adapter.close(True)
        pool.shutdown(wait=True)


@pytest.mark.parametrize('detector', [{'roi_max_x': 1.8,
    'dynamic_roi_geometry_verified': True, 'dynamic_roi_pose_semantics_verified': True}], indirect=True)
def test_lock_and_restore_require_the_applied_cloud(detector):
    h, _, _ = detector
    position = h.ros_node.create_publisher(VehiclePoseInput, '/mid360_obstacle_avoidance/vehicle_pose', 1)
    pose = VehiclePoseInput(source_id='hold-test', map_id='6:test', reference_point='controller_table_0x100',
                            x=.7, y=0., yaw=0., valid=True, localization_state=6)
    pose.header.frame_id = 'controller_map'
    adapter = DynamicTask()
    with concurrent.futures.ThreadPoolExecutor(max_workers=1) as pool:
        def cloud():
            pose.sequence += 1
            position.publish(pose)
            assert not h.send(line(3.)).stop_required

        def run(operation):
            future = pool.submit(operation)
            until = time.monotonic() + 8
            while not future.done() and time.monotonic() < until:
                cloud()
                time.sleep(.035)
            return future.result(timeout=.1)

        try:
            spec = dict(box_index=2, point18=[0., 0., 0.], point20=[1., 0., 0.],
                        map_id='6:test', phase='loading_min')
            run(lambda: adapter.prepare('hold-session', spec))
            run(adapter.enable)
            pose.x = 1.05
            while adapter.snapshot().get('detection', {}).get('max_x') != pytest.approx(1.47):
                cloud()
                if pose.sequence > 250:
                    pytest.fail('No cloud applied under the overshoot ROI')
                time.sleep(.035)
            pose.x = .99
            run(adapter.hold_minimum)
            held = adapter.snapshot()
            assert held['detection']['max_x'] == pytest.approx(1.47)
            assert held['detection']['position_source'] == 'held'
            pose.x = .4
            cloud()
            run(adapter.restore_fixed)
            fixed = adapter.snapshot()
            assert fixed['detection']['max_x'] == pytest.approx(1.8)
            assert fixed['detection']['position_source'] == 'fixed'
        finally:
            adapter.close(True)
