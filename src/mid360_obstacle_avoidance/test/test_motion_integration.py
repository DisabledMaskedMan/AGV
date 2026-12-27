"""Real detector: cloud-aligned motion stays isolated from the live vehicle."""
import time

import pytest
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from mid360_obstacle_avoidance.msg import (
    LoadingRoiContext, VehiclePoseInput, DynamicRoiState, SecondBoxMotion, SecondBoxDetectionState,
)
from mid360_obstacle_avoidance.srv import SetDynamicRoiMode
from test_obstacle_node import detector, line
from agv_base_driver.FirstAutoTestV8.second_box_motion import ImmediateEstimator


def test_timing_decoder_matches_ros_custommsg_serialization():
    from rclpy.serialization import serialize_message
    from agv_base_driver.FirstAutoTestV8.second_box_ros import decode_cloud_timing
    for frame in ('x', 'livox_frame', 'longer_frame_name'):
        msg=CustomMsg()
        msg.header.frame_id=frame
        msg.header.stamp.sec=1000
        msg.header.stamp.nanosec=123
        msg.timebase=1000000000123
        msg.points=[CustomPoint(offset_time=v,x=1.) for v in (0,98000000,40000000)]
        msg.point_num=len(msg.points)
        value=decode_cloud_timing(serialize_message(msg))
        assert value['point_num']==3 and value['max_offset_ns']==98000000
        assert value['span_s']==pytest.approx(.098) and value['header_timebase_agree']


@pytest.mark.parametrize('detector', [{'dynamic_roi_geometry_verified':True,
    'dynamic_roi_pose_semantics_verified':True}, {'dynamic_roi_geometry_verified':True,
    'dynamic_roi_pose_semantics_verified':True, 'cloud_timeout':.41}], indirect=True)
def test_shadow_active_cloud_alignment_and_motion_loss(detector):
    h, statuses, _ = detector
    strategy='immediate' if 'cloud_timeout: 0.41' in h.yaml_file.read_text() else 'rolling'
    node=h.ros_node; prefix='/mid360_obstacle_avoidance/'
    seen=[];applied=[]
    node.create_subscription(DynamicRoiState,prefix+'dynamic_roi_state',seen.append,
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(SecondBoxDetectionState,prefix+'second_box_detection_state',applied.append,
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    cp=node.create_publisher(LoadingRoiContext,prefix+'loading_context',1)
    pp=node.create_publisher(VehiclePoseInput,prefix+'vehicle_pose',1)
    mp=node.create_publisher(SecondBoxMotion,prefix+'second_box_motion',20)
    cloud=node.create_publisher(CustomMsg,'/test/mid360',qos_profile_sensor_data)
    mode=node.create_client(SetDynamicRoiMode,prefix+'set_dynamic_roi_mode')
    h.wait(lambda:seen and applied and mode.service_is_ready() and mp.get_subscription_count() and
           cp.get_subscription_count() and pp.get_subscription_count())
    ctx=LoadingRoiContext(session_id='motion-test',target_version=1,box_index=2,
        phase='loading',valid=True,map_id='map',reference_point='controller_table_0x100',
        point18=[0.,0.,3.141592653589793],point20=[1.,0.,3.141592653589793])
    ctx.header.frame_id='controller_map'
    pose=VehiclePoseInput(source_id='pose',map_id='map',reference_point=ctx.reference_point,
        x=.8,y=0.,yaw=3.141592653589793,valid=True,localization_state=6)
    pose.header.frame_id='controller_map'
    motion=SecondBoxMotion(source_id='motion',session_id='motion-test',target_version=1,
        map_id='map',mode='shadow',motion_start=strategy,stage='waiting',input_source='wheel',valid=True,qualified=False,
        raw_remaining=.2,estimated_remaining=0.,feedback_speed=0.,
        uncertainty_m=.005,clock_uncertainty_s=.001,source_age_s=.01,qualification_id='')
    motion.header.frame_id='controller_map'
    def inputs(with_motion=True):
        ctx.sequence+=1;pose.sequence+=1;cp.publish(ctx);pp.publish(pose)
        if with_motion:
            motion.sequence+=1;motion.header.stamp=node.get_clock().now().to_msg();mp.publish(motion)
        until=time.monotonic()+.04
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.005)
    def send(x,stamp=None,span_ns=0):
        m=CustomMsg();m.header.frame_id='livox_frame'
        m.header.stamp=stamp or node.get_clock().now().to_msg()
        m.points=[CustomPoint(x=float(a),y=float(b),z=float(c)) for a,b,c in line(x)]
        m.timebase=m.header.stamp.sec*1000000000+m.header.stamp.nanosec
        if span_ns: m.points[-1].offset_time=span_ns
        m.point_num=len(m.points);cloud.publish(m)
        h.wait(lambda:statuses and statuses[-1].header.stamp==m.header.stamp and
               applied and applied[-1].header.stamp==m.header.stamp)
        return statuses[-1]
    for _ in range(4):inputs()
    f=mode.call_async(SetDynamicRoiMode.Request(enabled=True,expected_revision=seen[-1].config_revision))
    h.wait(f.done);assert f.result().success
    for _ in range(4):inputs()
    send(2.5);h.wait(lambda:seen[-1].mode=='dynamic')
    assert seen[-1].effective_max_x==pytest.approx(1.72)
    assert applied[-1].position_source=='map'
    assert send(1.6).obstacle_detected, 'shadow must not change the real ROI'
    motion.mode='on'
    for _ in range(4):inputs()
    assert send(1.6).obstacle_detected, 'waiting retains original dynamic ROI'
    motion.stage='tracking'
    motion.qualified=False
    motion.qualification_id=''
    for _ in range(4):inputs()
    if strategy == 'immediate':
        # A buffered startup cloud predates takeover; process conservatively.
        from builtin_interfaces.msg import Time
        stamp_ns = motion.header.stamp.sec*1000000000+motion.header.stamp.nanosec-200000000
        old_stamp=Time(sec=stamp_ns//1000000000,nanosec=stamp_ns%1000000000)
        result=send(2.1,stamp=old_stamp)
        h.wait(lambda: seen[-1].mode=='conservative')
        assert result.obstacle_detected and result.stop_required
        assert applied[-1].valid and not applied[-1].remaining_valid
        assert applied[-1].position_source=='conservative_fixed'
        assert applied[-1].max_x==pytest.approx(2.205)
        for _ in range(2):inputs()
    # Immediate test permits a valid but timing-unqualified wheel estimate.
    result=send(1.6)
    h.wait(lambda:seen[-1].effective_max_x==pytest.approx(1.52))
    assert not result.stop_required
    assert applied[-1].valid
    assert applied[-1].header.stamp==result.header.stamp
    assert applied[-1].position_source=='wheel_compensated'
    assert applied[-1].motion_source=='motion'
    assert applied[-1].motion_sequence>0
    assert applied[-1].remaining_distance==pytest.approx(0.)
    assert applied[-1].max_x==pytest.approx(1.52)
    # Use the immediate estimator itself to generate the three acceptance distances.
    def estimate(remaining):
        anchor=dict(sequence=1,map=[1.-remaining,0.,3.141592653589793],
                    wheel=[0.,0.,0.],stamp=1000.,monotonic=0.)
        return ImmediateEstimator((1.,0.,3.141592653589793),'map').update(dict(
            map_id='map',map_anchor=anchor,stamp=1000.,monotonic=0.,
            table={'60':[0.,0.,0.],'20':[0.]},
            status={'agvSpeed':{'x':0.,'t':0.}},
            sources={'wheel':{'observation_midpoint':1000.}}))
    for remaining,boundary in ((.5,2.020),(.2,1.720),(0.,1.520)):
        value=estimate(remaining)
        motion.estimated_remaining=value['estimated_remaining']
        motion.raw_remaining=value['raw_remaining']
        for _ in range(2):inputs()
        assert not send(boundary+.08).obstacle_detected
        assert applied[-1].position_source=='wheel_compensated' and applied[-1].valid, seen[-1].reason
        assert applied[-1].max_x==pytest.approx(boundary)
        assert send(boundary-.08).obstacle_detected, 'obstacle inside each shrunken ROI must stop'
    if strategy == 'immediate':
        # Real failure: latest delivered motion is 127 ms behind this frame.
        for _ in range(2):inputs()
        delayed=motion.header.stamp
        until=time.monotonic()+.13
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.005)
        result=send(2.1)
        h.wait(lambda:seen[-1].mode=='conservative')
        assert result.obstacle_detected and applied[-1].position_source=='conservative_fixed'
        frozen=applied[-1]
        for _ in range(2):inputs()
        assert applied[-1].header==frozen.header and applied[-1].max_x==frozen.max_x
        result=send(2.1)
        h.wait(lambda: seen[-1].mode=='dynamic')
        assert not result.stop_required and applied[-1].remaining_valid
        assert applied[-1].position_source=='wheel_compensated'
    # A 100ms frame carries additional motion uncertainty, even at zero speed.
    result=send(2.5,stamp=motion.header.stamp,span_ns=100000000)
    h.wait(lambda:applied[-1].header.stamp==result.header.stamp)
    assert applied[-1].cloud_span_s==pytest.approx(.1)
    assert applied[-1].max_offset_ns==100000000 and applied[-1].header_timebase_agree
    assert applied[-1].valid, seen[-1].reason
    assert applied[-1].timebase==result.header.stamp.sec*1000000000+result.header.stamp.nanosec
    assert applied[-1].uncertainty_m>=.01
    # Heartbeats and newer motion estimates cannot rewrite the last detected frame.
    frame=applied[-1].header.stamp
    previous_boundary=1.52
    for d in (.1,.05):
        motion.estimated_remaining=d
        for _ in range(3):inputs()
        assert applied[-1].header.stamp==frame
        assert applied[-1].max_x==pytest.approx(previous_boundary)
        result=send(2.5)
        h.wait(lambda:applied[-1].header.stamp==result.header.stamp)
        assert applied[-1].max_x==pytest.approx(1.52+d)
        assert applied[-1].remaining_distance==pytest.approx(d)
        frame=result.header.stamp
        previous_boundary=1.52+d
    assert send(1.4).obstacle_detected, 'real obstacles within the compensated ROI still stop'
    # Keep original inputs/cloud fresh while the independent motion stream disappears.
    until=time.monotonic()+.45
    while time.monotonic()<until:
        inputs(with_motion=False);send(2.5)
    h.wait(lambda:seen[-1].fault and 'motion' in seen[-1].reason.lower())
    assert statuses[-1].stop_required


@pytest.mark.parametrize('detector', [{'dynamic_roi_geometry_verified':True,
    'dynamic_roi_pose_semantics_verified':True}], indirect=True)
def test_direct_coordinates_hold_and_ignore_old_motion(detector):
    h, statuses, _ = detector
    node=h.ros_node; prefix='/mid360_obstacle_avoidance/'
    seen=[];applied=[]
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(DynamicRoiState,prefix+'dynamic_roi_state',seen.append,qos)
    node.create_subscription(SecondBoxDetectionState,prefix+'second_box_detection_state',applied.append,qos)
    cp=node.create_publisher(LoadingRoiContext,prefix+'loading_context',1)
    pp=node.create_publisher(VehiclePoseInput,prefix+'vehicle_pose',1)
    mp=node.create_publisher(SecondBoxMotion,prefix+'second_box_motion',1)
    mode=node.create_client(SetDynamicRoiMode,prefix+'set_dynamic_roi_mode')
    h.wait(lambda:seen and mode.service_is_ready() and cp.get_subscription_count() and pp.get_subscription_count())
    ctx=LoadingRoiContext(session_id='direct',target_version=1,box_index=2,direct_pose=True,
        phase='loading',valid=True,map_id='map',reference_point='controller_table_0x100',
        point18=[0.,0.,0.],point20=[1.,0.,0.])
    ctx.header.frame_id='controller_map'
    pose=VehiclePoseInput(source_id='direct',map_id='map',reference_point=ctx.reference_point,
        x=.8,y=0.,yaw=0.,valid=True,localization_state=6)
    pose.header.frame_id='controller_map'
    def tick(x=None,valid=True):
        ctx.sequence+=1;cp.publish(ctx)
        if x is not None:
            pose.sequence+=1;pose.x=x;pose.valid=valid;pp.publish(pose)
        end=time.monotonic()+.045
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.005)
    tick()
    h.wait(lambda:seen[-1].session_id=='direct')
    tick(.8)
    h.wait(lambda:seen[-1].pose_age<.2 and seen[-1].reason!='Waiting for the first coordinate of this target')
    f=mode.call_async(SetDynamicRoiMode.Request(enabled=True,expected_revision=seen[-1].config_revision))
    h.wait(f.done);assert f.result().success
    tick(.8)
    result=h.send(line(1.6))
    h.wait(lambda:applied and applied[-1].header.stamp==result.header.stamp)
    assert result.obstacle_detected and applied[-1].position_source=='map'
    assert applied[-1].max_x==pytest.approx(1.72)
    # A malformed old compensation stream is completely irrelevant to this task.
    mp.publish(SecondBoxMotion(mode='on',session_id='direct',target_version=1,map_id='map',valid=False))
    tick(1.)
    result=h.send(line(1.6))
    h.wait(lambda:applied[-1].header.stamp==result.header.stamp)
    assert not result.stop_required and applied[-1].max_x==pytest.approx(1.52)
    # Keep cloud and task heartbeat alive while the coordinate stream stops.
    for _ in range(15):
        tick()
        result=h.send(line(1.6))
        assert not result.stop_required
    h.wait(lambda:seen[-1].holding_pose)
    assert not seen[-1].fault and seen[-1].effective_max_x==pytest.approx(1.52)
    tick(1.,valid=False)
    assert not h.send(line(1.6)).stop_required
    tick(.9)
    h.wait(lambda:seen[-1].effective_max_x==pytest.approx(1.62) and not seen[-1].holding_pose)
    assert h.send(line(1.6)).obstacle_detected
    # New target requires a coordinate received after its binding.
    ctx.target_version+=1;ctx.point20=[2.,0.,0.];tick()
    h.wait(lambda:seen[-1].fault)
    tick(1.9)
    assert not h.send(line(2.5)).stop_required
    # Coordinate processing is independent of the cloud/display rates. Exercise
    # 24 Hz, 50 Hz and irregular arrivals on the real detector, with no cloud
    # during each burst; the next cloud must use its last received coordinate.
    for intervals in ([1/24]*24,[1/50]*50,[.007,.043,.121,.021,.083]*4):
        started=time.monotonic();deadline=started;next_context=started
        for index,interval in enumerate(intervals):
            deadline+=interval
            now=time.monotonic()
            if now>=next_context:
                ctx.sequence+=1;cp.publish(ctx);next_context=now+.1
            distance=.1+(index%9)*.025
            pose.sequence+=1;pose.x=2.-distance;pp.publish(pose)
            while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.001)
        expected=1.52+distance
        h.wait(lambda:abs(seen[-1].effective_max_x-expected)<1e-8)
        assert not seen[-1].holding_pose and seen[-1].direct_pose
        # Web publication never substitutes a new frame for the old cloud.
        previous_stamp=applied[-1].header.stamp
        tick()
        assert applied[-1].header.stamp==previous_stamp
        result=h.send(line(expected-.04))
        h.wait(lambda:applied[-1].header.stamp==result.header.stamp)
        assert result.obstacle_detected
        assert applied[-1].max_x==pytest.approx(expected)
        assert applied[-1].position_source=='map'
