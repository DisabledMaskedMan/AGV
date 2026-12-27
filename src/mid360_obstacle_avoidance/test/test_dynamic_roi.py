"""Real node, isolated ROS domain, synthetic tasks/poses/clouds and copied YAML."""
import math
import time
import pytest
from rclpy.qos import QoSProfile, DurabilityPolicy
from mid360_obstacle_avoidance.msg import LoadingRoiContext, VehiclePoseInput, DynamicRoiState
from mid360_obstacle_avoidance.srv import ManageRois, SetDynamicRoiMode, SetRoiBoundary, ApplyDetectorConfig
from std_srvs.srv import Trigger
from test_obstacle_node import detector, line


@pytest.mark.parametrize('detector', [{'enable_web_editor': True,
    'dynamic_roi_geometry_verified': True, 'dynamic_roi_pose_semantics_verified': True}], indirect=True)
def test_dynamic_detection_persistence_and_fault_recovery(detector):
    h, statuses, _ = detector
    node = h.ros_node
    prefix = '/mid360_obstacle_avoidance/'
    seen = []
    node.create_subscription(DynamicRoiState, prefix+'dynamic_roi_state', seen.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    cp = node.create_publisher(LoadingRoiContext, prefix+'loading_context', 1)
    pp = node.create_publisher(VehiclePoseInput, prefix+'vehicle_pose', 1)
    mode = node.create_client(SetDynamicRoiMode, prefix+'set_dynamic_roi_mode')
    manage = node.create_client(ManageRois, prefix+'manage_rois')
    legacy = node.create_client(SetRoiBoundary, prefix+'set_roi_boundary')
    save = node.create_client(Trigger, prefix+'save_roi')
    config = node.create_client(ApplyDetectorConfig, prefix+'apply_detector_config')
    h.wait(lambda: seen and mode.service_is_ready() and manage.service_is_ready() and
           cp.get_subscription_count() and pp.get_subscription_count())

    def call(client, request):
        f=client.call_async(request);h.wait(f.done);return f.result()
    def edit(action, index=0, boundary='', value=0.):
        return call(manage, ManageRois.Request(action=action,index=index,boundary=boundary,
            value=value,expected_revision=seen[-1].config_revision))
    def toggle(enabled):
        response=call(mode,SetDynamicRoiMode.Request(enabled=enabled,expected_revision=seen[-1].config_revision))
        h.wait(lambda: seen[-1].config_revision==response.state.config_revision)
        return response
    assert edit('set', boundary='roi_max_x', value=1.56229).success
    h.wait(lambda: abs(seen[-1].manual_max_x-1.56229)<1e-8)
    assert edit('add').success
    h.wait(lambda: len(seen[-1].effective_rois.rois)==2)
    assert edit('set',1,'roi_max_x',3.5).success
    h.wait(lambda: seen[-1].effective_rois.rois[1].max_x==3.5)
    assert edit('set',1,'roi_min_x',3.).success
    h.wait(lambda: seen[-1].effective_rois.rois[1].min_x==3.)
    fields=('min_x','max_x','min_y','max_y','min_z','max_z')
    other=tuple(getattr(seen[-1].effective_rois.rois[1],f) for f in fields)
    before=h.yaml_file.read_bytes()
    rejected=toggle(True)
    assert not rejected.success and not rejected.state.enabled

    ctx=LoadingRoiContext(session_id='test-run',target_version=1,box_index=2,phase='loading',
        map_id='test-map',reference_point='controller_table_0x100',valid=True,
        point18=[9.,0.,math.pi],point20=[10.,0.,math.pi])
    pose=VehiclePoseInput(source_id='synthetic',map_id='test-map',reference_point=ctx.reference_point,
        x=9.2,y=0.,yaw=math.pi,valid=True,localization_state=6)
    ctx.header.frame_id=pose.header.frame_id="controller_map"
    def sample(x=None, valid=True):
        if x is not None:pose.x=x
        ctx.sequence+=1;pose.sequence+=1;pose.valid=valid
        cp.publish(ctx);pp.publish(pose)
        h.wait(lambda: seen[-1].session_id==ctx.session_id and seen[-1].pose_age<.2)
        end=time.monotonic()+.035
        while time.monotonic()<end:
            import rclpy;rclpy.spin_once(node,timeout_sec=.01)
    for _ in range(4):sample()
    assert not h.send(line(2.5)).stop_required
    first_switch = len(statuses)
    result = toggle(True)
    assert result.success and not result.state.evaluation_valid
    sample()
    assert not any(status.stop_required for status in statuses[first_switch:]), ([(m.data_valid,m.obstacle_detected,m.stop_required,m.header.stamp.sec) for m in statuses[first_switch:]],[(m.mode,m.fault,m.reason) for m in seen[-8:]])
    h.send(line(1.8));h.wait(lambda: seen[-1].mode=='dynamic')
    assert abs(seen[-1].effective_max_x-2.205)<1e-8
    assert statuses[-1].obstacle_detected
    assert toggle(False).success
    sample()
    assert statuses[-1].stop_required, 'Keep an existing obstacle decision until the fixed box has a fresh cloud'
    assert not h.send(line(2.3)).stop_required
    for _ in range(4):sample()
    assert toggle(True).success
    assert not h.send(line(2.3)).stop_required
    revision=seen[-1].config_revision
    assert not edit('set',0,'roi_max_x',4.).success
    assert not edit('delete',0).success
    assert not edit('set',0,'roi_min_x',1.55).success
    assert not call(legacy,SetRoiBoundary.Request(boundary='roi_max_x',value=4.)).success
    assert not call(node.create_client(Trigger,prefix+'reset_roi'),Trigger.Request()).success
    # Normal motion approaches by small steps; no target rebinding needed.
    for i in range(1,31):sample(9.2+i*.02)
    result=h.send(line(1.8))
    assert not result.obstacle_detected and not result.stop_required
    h.wait(lambda: abs(seen[-1].effective_max_x-1.72)<1e-8)
    assert abs(seen[-1].effective_max_x-1.72)<1e-8
    assert seen[-1].config_revision==revision
    assert tuple(getattr(seen[-1].effective_rois.rois[1],f) for f in fields)==other
    assert h.send(line(3.2)).obstacle_detected
    assert h.yaml_file.read_bytes()==before
    assert call(save,Trigger.Request()).success
    import yaml
    assert yaml.safe_load(h.yaml_file.read_text())['mid360_obstacle_avoidance']['ros__parameters']['roi_max_x']==1.56229
    for _ in range(3):sample()
    assert call(config,ApplyDetectorConfig.Request(cluster_distance_threshold=.1,
        min_obstacle_points=3,min_cluster_diagonal=.05,min_cluster_volume=0.,cloud_timeout=.4)).success
    import yaml
    assert yaml.safe_load(h.yaml_file.read_text())['mid360_obstacle_avoidance']['ros__parameters']['roi_max_x']==1.56229
    sample(valid=False)
    h.send(line(2.5));h.wait(lambda: seen[-1].fault)
    assert statuses[-1].data_valid and statuses[-1].stop_required
    assert not statuses[-1].obstacle_detected and math.isnan(statuses[-1].nearest_distance)
    assert seen[-1].effective_max_x==2.205
    assert not h.set_enabled(False).stop_required
    assert not toggle(True).success, 'invalid pose must prevent enabling dynamic mode'
    assert h.set_enabled(True).stop_required
    for _ in range(4):sample(valid=True)
    assert statuses[-1].stop_required, 'recovery must wait for a fresh cloud'
    assert not h.send(line(2.5)).stop_required
    h.wait(lambda: not seen[-1].fault)
    # Timer detects lost telemetry without requiring another point cloud.
    # ROS topics have independent delivery order; wait for both fresh outputs.
    h.wait(lambda: seen[-1].fault and statuses[-1].stop_required,timeout=1.5)
    assert statuses[-1].stop_required
    assert toggle(False).success
    assert seen[-1].effective_max_x==1.56229
    h.send(line(1.7));assert not statuses[-1].stop_required


@pytest.mark.parametrize('detector', [{'enable_web_editor': True}], indirect=True)
def test_unverified_mode_cannot_be_enabled(detector):
    h,_,_=detector
    client=h.ros_node.create_client(SetDynamicRoiMode,'/mid360_obstacle_avoidance/set_dynamic_roi_mode')
    h.wait(client.service_is_ready)
    f=client.call_async(SetDynamicRoiMode.Request(enabled=True,expected_revision=0));h.wait(f.done)
    result=f.result()
    assert not result.success and not result.state.enabled
    assert result.state.effective_max_x==3.


@pytest.mark.parametrize('detector', [{'enable_web_editor': True,
    'dynamic_roi_geometry_verified': True, 'dynamic_roi_pose_semantics_verified': True}], indirect=True)
def test_input_rejection_and_runtime_fault_sources(detector):
    h, statuses, _ = detector
    node=h.ros_node
    prefix='/mid360_obstacle_avoidance/'
    seen=[]
    node.create_subscription(DynamicRoiState,prefix+'dynamic_roi_state',seen.append,
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    cp=node.create_publisher(LoadingRoiContext,prefix+'loading_context',1)
    pp=node.create_publisher(VehiclePoseInput,prefix+'vehicle_pose',1)
    mode=node.create_client(SetDynamicRoiMode,prefix+'set_dynamic_roi_mode')
    h.wait(lambda: seen and mode.service_is_ready() and cp.get_subscription_count() and pp.get_subscription_count())
    def toggle(enabled=True, revision=None):
        future=mode.call_async(SetDynamicRoiMode.Request(enabled=enabled,
            expected_revision=seen[-1].config_revision if revision is None else revision))
        h.wait(future.done)
        return future.result()
    assert not toggle().success
    ctx=LoadingRoiContext(session_id='inputs-a',target_version=1,sequence=1,box_index=2,
        phase='loading',map_id='map',reference_point='controller_table_0x100',
        valid=True,point18=[1.,0.,0.],point20=[0.,0.,0.])
    ctx.header.frame_id='controller_map'
    cp.publish(ctx)
    h.wait(lambda: seen[-1].session_id==ctx.session_id)
    assert 'pose' in toggle().message.lower()
    pose=VehiclePoseInput(source_id='input-tests',map_id='map',reference_point=ctx.reference_point,
        x=.2,y=0.,yaw=0.,valid=True,localization_state=6)
    pose.header.frame_id='controller_map'
    def sample(context=True, position=True):
        ctx.sequence+=1;pose.sequence+=1
        if context:cp.publish(ctx)
        if position:pp.publish(pose)
        until=time.monotonic()+.04
        while time.monotonic()<until:
            import rclpy
            rclpy.spin_once(node,timeout_sec=.01)
    for _ in range(4):sample()
    duplicate=node.create_publisher(VehiclePoseInput,prefix+'vehicle_pose',1)
    h.wait(lambda: node.count_publishers(prefix+'vehicle_pose')==2)
    assert 'Multiple' in toggle().message
    node.destroy_publisher(duplicate)
    h.wait(lambda: node.count_publishers(prefix+'vehicle_pose')==1)
    for _ in range(3):sample()
    assert toggle().success
    for _ in range(4):sample()
    h.send(line(4.));h.wait(lambda: seen[-1].mode=='dynamic')
    # A live task cannot hide a missing pose.
    for _ in range(14):sample(position=False)
    h.wait(lambda: seen[-1].fault and 'pose' in seen[-1].reason.lower())
    h.wait(lambda: statuses[-1].stop_required)
    for _ in range(4):sample()
    assert not h.send(line(4.)).stop_required
    # Map changes latch until a new task session establishes a binding.
    pose.map_id='other'
    sample()
    h.wait(lambda: seen[-1].fault and 'Map' in seen[-1].reason)
    pose.map_id='map'
    for _ in range(4):sample()
    assert not toggle().success
    previous_revision=seen[-1].config_revision
    ctx.session_id='inputs-b';ctx.sequence=0
    for _ in range(4):sample()
    assert not toggle(False,previous_revision).success, 'old task must not disable a replacement session'
    h.send(line(4.));h.wait(lambda: seen[-1].mode=='dynamic')
    # Duplicate publishers are a runtime fault as well as an enable rejection.
    duplicate=node.create_publisher(LoadingRoiContext,prefix+'loading_context',1)
    h.wait(lambda: seen[-1].fault and 'Multiple' in seen[-1].reason)
    h.wait(lambda: statuses[-1].stop_required)
    node.destroy_publisher(duplicate)
    for _ in range(4):sample()
    assert toggle(False).success


@pytest.mark.parametrize(('detector', 'overshoot'), [
    ({'roi_max_x': 1.8, 'cloud_timeout': .6, 'dynamic_roi_geometry_verified': True,
      'dynamic_roi_pose_semantics_verified': True}, overshoot) for overshoot in (0., .05)
], indirect=['detector'])
def test_second_box_minimum_stays_applied_after_dropoff(detector, overshoot):
    h, statuses, _ = detector
    node = h.ros_node
    prefix = '/mid360_obstacle_avoidance/'
    seen = []
    node.create_subscription(DynamicRoiState, prefix+'dynamic_roi_state', seen.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    context = node.create_publisher(LoadingRoiContext, prefix+'loading_context', 1)
    position = node.create_publisher(VehiclePoseInput, prefix+'vehicle_pose', 1)
    mode = node.create_client(SetDynamicRoiMode, prefix+'set_dynamic_roi_mode')
    h.wait(lambda: seen and mode.service_is_ready() and context.get_subscription_count()
           and position.get_subscription_count())
    ctx = LoadingRoiContext(session_id='six-box', target_version=1, box_index=2,
        phase='loading_min', map_id='map', reference_point='controller_table_0x100',
        valid=True, direct_pose=True, point18=[0., 0., 0.], point20=[1., 0., 0.])
    pose = VehiclePoseInput(source_id='vehicle', map_id=ctx.map_id, reference_point=ctx.reference_point,
        x=.7, y=0., yaw=0., valid=True, localization_state=6)
    ctx.header.frame_id = pose.header.frame_id = 'controller_map'

    def sample(x, valid=True):
        pose.x, pose.valid = x, valid
        ctx.sequence += 1
        pose.sequence += 1
        context.publish(ctx)
        position.publish(pose)

    def toggle(enabled):
        result = mode.call_async(SetDynamicRoiMode.Request(enabled=enabled,
            expected_revision=seen[-1].config_revision))
        h.wait(result.done)
        assert result.result().success

    ctx.sequence = 1
    context.publish(ctx)
    h.wait(lambda: seen[-1].session_id == ctx.session_id)
    sample(.7)
    h.wait(lambda: seen[-1].session_id == ctx.session_id and seen[-1].remaining_valid
           and seen[-1].remaining_distance == pytest.approx(.3))
    assert not h.send(line(3.)).stop_required
    toggle(True)
    assert not h.send(line(3.)).stop_required
    sample(.7, valid=False)
    h.wait(lambda: seen[-1].mode == 'conservative')
    assert not h.send(line(3.)).stop_required
    assert h.send(line(2.)).stop_required
    assert not h.send(line(3.)).stop_required

    expected = 1.52 - overshoot
    sample(1. + overshoot)
    h.wait(lambda: seen[-1].mode == 'dynamic' and seen[-1].effective_max_x == pytest.approx(expected))
    assert not h.send(line(3.)).stop_required
    # A smaller calculated value never applied to a valid cloud must not be recorded.
    sample(1.15)
    h.wait(lambda: seen[-1].effective_max_x == pytest.approx(1.37))
    sample(.99)
    h.wait(lambda: seen[-1].effective_max_x == pytest.approx(1.53))
    assert not h.send(line(3.)).stop_required
    ctx.phase = 'hold_min'
    sample(.99)
    h.wait(lambda: seen[-1].mode == 'held')
    assert not seen[-1].evaluation_valid
    assert not h.send(line(3.)).stop_required
    h.wait(lambda: seen[-1].evaluation_valid)
    assert seen[-1].effective_max_x == pytest.approx(expected)
    assert not seen[-1].fault
    sample(.4)
    assert not h.send(line(1.65)).stop_required
    assert seen[-1].effective_max_x == pytest.approx(expected)
    assert h.send(line(1.3)).stop_required
    assert not h.send(line(1.65)).stop_required
    # The real point-cloud timeout still requests a stop even with the ROI locked.
    h.wait(lambda: statuses[-1].stop_required and not statuses[-1].data_valid, timeout=2.)
    assert not h.send(line(3.)).stop_required
    assert seen[-1].mode == 'held' and not seen[-1].fault
    toggle(False)
    assert h.send(line(1.65)).stop_required
    h.wait(lambda: seen[-1].evaluation_valid and not seen[-1].enabled)
    assert seen[-1].effective_max_x == 1.8
