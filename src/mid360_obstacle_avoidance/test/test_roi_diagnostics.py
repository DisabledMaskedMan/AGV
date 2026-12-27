"""Exercise diagnostics against the same synthetic cloud used for the stop decision."""
import json
import pytest
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from test_obstacle_node import detector, line


@pytest.mark.parametrize('detector', [{'enable_web_editor': True}], indirect=True)
def test_diagnostics_identify_same_cloud_and_actual_cluster(detector):
    h, statuses, _ = detector
    received = []
    h.ros_node.create_subscription(String, '/mid360_obstacle_avoidance/roi_diagnostics',
                                   lambda msg: received.append(json.loads(msg.data)),
                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    status = h.send(line(1.0))
    h.wait(lambda: received and received[-1]['stamp_sec'] == status.header.stamp.sec)
    diag = received[-1]
    assert status.obstacle_detected and diag['sensor'] == 'mid360_obstacle_avoidance'
    assert diag['stamp_nanosec'] == status.header.stamp.nanosec
    roi = diag['rois'][0]
    assert roi['index'] == 1 and roi['accepted_points'] == status.obstacle_points
    assert roi['bounds'][0] == pytest.approx(.2) and roi['bounds'][1] == pytest.approx(3.)
    assert roi['clusters'][0]['min'][0] == pytest.approx(1.)
    assert len(roi['accepted_sample']) == roi['accepted_points']

