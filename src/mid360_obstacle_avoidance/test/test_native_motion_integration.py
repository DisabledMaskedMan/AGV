"""Real C++ crop against native replay positions in an isolated ROS domain.

Recorded positions are used; wall-clock mapping and qualification are synthetic
test fixtures. This cannot qualify real controller clocks or enable the vehicle.
"""
import copy
import json
import math
import os
from pathlib import Path
import time
from types import SimpleNamespace

import pytest
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from mid360_obstacle_avoidance.msg import LoadingRoiContext, VehiclePoseInput, DynamicRoiState, SecondBoxMotion, SecondBoxDetectionState
from mid360_obstacle_avoidance.srv import SetDynamicRoiMode
from agv_base_driver.FirstAutoTestV8.second_box_ros import TestRos as RosPublisher
from test_obstacle_node import detector, line


@pytest.mark.parametrize('detector',[{'dynamic_roi_geometry_verified':True,
    'dynamic_roi_pose_semantics_verified':True}],indirect=True)
def test_native_replay_actual_same_frame_crop_and_protection(detector):
    path=os.environ.get('NATIVE_REPLAY_PATH')
    if not path:
        pytest.skip('Set NATIVE_REPLAY_PATH to an arrival-ordered native replay')
    rows=[json.loads(line)['estimate'] for line in Path(path).read_text().splitlines()]
    candidates=[r for r in rows if r['stage']=='tracking']
    selected=[min(candidates,key=lambda r:abs(r['estimated_remaining']-d)) for d in (.3,.1,0.,-.009)]
    assert all(not r['qualified'] for r in selected)
    h,statuses,_=detector;node=h.ros_node;prefix='/mid360_obstacle_avoidance/'
    states=[];applied=[]
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(DynamicRoiState,prefix+'dynamic_roi_state',states.append,qos)
    node.create_subscription(SecondBoxDetectionState,prefix+'second_box_detection_state',applied.append,qos)
    cp=node.create_publisher(LoadingRoiContext,prefix+'loading_context',1)
    pp=node.create_publisher(VehiclePoseInput,prefix+'vehicle_pose',1)
    mp=node.create_publisher(SecondBoxMotion,prefix+'second_box_motion',20)
    cloud=node.create_publisher(CustomMsg,'/test/mid360',qos_profile_sensor_data)
    mode=node.create_client(SetDynamicRoiMode,prefix+'set_dynamic_roi_mode')
    h.wait(lambda:states and applied and mode.service_is_ready() and cp.get_subscription_count()
           and pp.get_subscription_count() and mp.get_subscription_count())
    target=[9.5113,-.5042,-3.13554];u=[-math.cos(target[2]),-math.sin(target[2])]
    ctx=LoadingRoiContext(session_id='native-isolated',target_version=1,box_index=2,
        phase='loading',valid=True,map_id='6:11009_1',reference_point='controller_table_0x100',
        point18=[target[0]-u[0],target[1]-u[1],target[2]],point20=target)
    ctx.header.frame_id='controller_map'
    pose=VehiclePoseInput(source_id='native-isolated-raw',map_id=ctx.map_id,
        reference_point=ctx.reference_point,x=target[0]-.5*u[0],y=target[1]-.5*u[1],
        yaw=target[2],valid=True,localization_state=6)
    pose.header.frame_id='controller_map'
    publisher=SimpleNamespace(motion_type=SecondBoxMotion,motion_publisher=mp)
    value=copy.deepcopy(selected[0]);value.update(mode='shadow',source_id='native-isolated-motion',
        session_id=ctx.session_id,target_version=1,map_id=ctx.map_id,sequence=0)
    def inputs(with_motion=True):
        ctx.sequence+=1;pose.sequence+=1;cp.publish(ctx);pp.publish(pose)
        if with_motion:
            value['sequence']+=1
            value['stamp']=node.get_clock().now().nanoseconds/1e9
            RosPublisher.publish_motion(publisher,value)
        until=time.monotonic()+.025
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.002)
    def send(x,span=0):
        msg=CustomMsg();msg.header.frame_id='livox_frame'
        sec=math.floor(value['stamp'])
        msg.header.stamp.sec=sec;msg.header.stamp.nanosec=int((value['stamp']-sec)*1e9)
        msg.timebase=sec*10**9+msg.header.stamp.nanosec
        msg.points=[CustomPoint(x=float(a),y=float(b),z=float(c)) for a,b,c in line(x)]
        msg.points[-1].offset_time=span;msg.point_num=len(msg.points);cloud.publish(msg)
        h.wait(lambda:statuses and applied and statuses[-1].header.stamp==msg.header.stamp
               and applied[-1].header.stamp==msg.header.stamp)
        return statuses[-1]
    for _ in range(4):inputs()
    future=mode.call_async(SetDynamicRoiMode.Request(enabled=True,expected_revision=states[-1].config_revision))
    h.wait(future.done);assert future.result().success
    for _ in range(4):inputs()
    send(2.5);h.wait(lambda:states[-1].mode=='dynamic')
    inputs();assert send(1.95).obstacle_detected
    assert applied[-1].position_source=='map'
    assert applied[-1].max_x==pytest.approx(2.02)

    # Explicit synthetic clock/error fixture. These values are never written
    # into a qualification report or used by a live MotionMonitor.
    value.update(mode='on',qualified=True,qualification_id='isolated-synthetic-clock-only',
                 uncertainty_m=.001,clock_uncertainty_s=.001,source_age_s=0.)
    for candidate in selected:
        value.update(estimated_remaining=candidate['estimated_remaining'],feedback_speed=candidate['feedback_speed'])
        for _ in range(3):inputs()
        expected=min(2.205,1.52+value['estimated_remaining'])
        result=send(expected+.04,100000000)
        assert result.data_valid and not result.stop_required, states[-1].reason
        assert applied[-1].valid and applied[-1].position_source=='wheel_compensated'
        assert applied[-1].motion_source==value['source_id']
        assert applied[-1].max_x==pytest.approx(expected,abs=1e-6)
        assert applied[-1].remaining_distance==pytest.approx(value['estimated_remaining'],abs=1e-6)
        assert applied[-1].cloud_span_s==pytest.approx(.1)
        inputs();assert send(expected-.04).obstacle_detected
    # Qualification no longer gates takeover; the boundary keeps following the
    # prediction while timing and staleness inputs stay within limits.
    value['qualified']=False;inputs();send(2.5)
    assert not states[-1].fault
    assert states[-1].mode=='dynamic'
    assert applied[-1].motion_source==value['source_id']
