"""Actual node with synthetic clouds on an isolated ROS domain and temporary YAML."""
import os
import signal
import subprocess
import time

import pytest
import rclpy
from rclpy.context import Context
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger
from mid360_obstacle_avoidance.msg import RoiCollection
from mid360_obstacle_avoidance.srv import ManageRois
from test_obstacle_node import detector, line


def restart_rois(config):
    domain = 210 + os.getpid() % 10
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('multi_roi_restart_probe', context=context)
    seen = []
    node.create_subscription(RoiCollection, '/mid360_obstacle_avoidance/roi_collection',
        seen.append, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    environment = dict(os.environ, ROS_DOMAIN_ID=str(domain))
    child = subprocess.Popen([os.environ['MID360_NODE_EXECUTABLE'], '--ros-args', '--params-file', str(config),
        '-p', 'enable_web_editor:=true', '-p', 'detection_enabled_on_start:=false',
        '-p', 'roi_config_file:='+str(config.resolve())], env=environment,
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        deadline=time.monotonic()+8
        while not seen and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            assert child.poll() is None
        assert seen, 'No ROI collection after restart'
        return [(r.min_x,r.max_x,r.min_y,r.max_y,r.min_z,r.max_z) for r in seen[-1].rois]
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            try: child.wait(timeout=5)
            except subprocess.TimeoutExpired: child.kill();child.wait(timeout=5)
        node.destroy_node();context.shutdown()


@pytest.mark.parametrize('detector',[{'enable_web_editor': True}],indirect=True)
def test_independent_regions_and_persistence(detector):
    h, _, _ = detector
    manager=h.ros_node.create_client(ManageRois,'/mid360_obstacle_avoidance/manage_rois')
    save=h.ros_node.create_client(Trigger,'/mid360_obstacle_avoidance/save_roi')
    state=[]
    h.ros_node.create_subscription(RoiCollection,'/mid360_obstacle_avoidance/roi_collection',
        state.append,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    h.wait(lambda: manager.service_is_ready() and save.service_is_ready() and state)
    revision=state[-1].revision
    def change(action,index=0,boundary='',value=0.0,expected=None):
        nonlocal revision
        request=ManageRois.Request(action=action,index=index,boundary=boundary,value=value,
            expected_revision=revision if expected is None else expected)
        future=manager.call_async(request);h.wait(future.done)
        response=future.result();revision=response.collection.revision
        return response
    def persist():
        future=save.call_async(Trigger.Request());h.wait(future.done)
        assert future.result().success, future.result().message
    original=h.yaml_file.read_bytes()
    assert h.send(line(.8)).obstacle_points==3
    added=change('add');assert added.success and len(added.collection.rois)==2
    assert h.send(line(.8)).obstacle_points==3, 'overlap must not double count'
    bad=change('set',1,'roi_max_x',4.5,expected=revision-1)
    assert not bad.success and bad.collection.rois[1].max_x==3.0
    assert change('set',1,'roi_max_x',4.5).success
    assert change('set',1,'roi_min_x',3.5).success
    assert h.send(line(4.0)).obstacle_detected
    assert h.send(line(2.0)).obstacle_detected
    assert not h.send(line(2.0)[:2]+line(4.0)[:2]).obstacle_detected, 'small independent clusters must not be combined'
    assert h.send(line(2.0)+line(4.0)).obstacle_points==6
    assert h.yaml_file.read_bytes()==original, 'changes remain in memory until save'
    persist()
    text=h.yaml_file.read_text()
    assert 'extra_roi_boxes:' in text and '# Preserve calibration comments' in text
    assert len(restart_rois(h.yaml_file))==2
    assert change('delete',0).success
    assert h.send(line(4.0)).obstacle_detected, 'promoted second ROI remains active'
    assert not change('delete',0).success, 'last ROI cannot be deleted'
    persist()
    assert len(restart_rois(h.yaml_file))==1
