import math
import json

import pytest
import numpy as np

from agv_base_driver.FirstAutoTestV8.workflows.mapping_wall import (
    WallDistanceError,
    WallDistanceMappingController,
    estimate_front_wall,
    FixedModelFrontWallTracker,
)
import agv_base_driver.FirstAutoTestV8.workflows.mapping_wall as mapping_wall
from agv_base_driver.FirstAutoTestV8.table_api import RosScanSubscriber


class _RosScanSocket:
    def __init__(self, messages):
        self.messages = list(messages)
        self.sent = []

    def send(self, payload):
        self.sent.append(json.loads(payload))

    def recv(self):
        return json.dumps(self.messages.pop(0))

    def settimeout(self, _value):
        return None

    def close(self):
        return None


class _RosScanWebSocketModule:
    def __init__(self, socket):
        self.socket = socket

    def create_connection(self, url, timeout):
        self.url = url
        self.timeout = timeout
        return self.socket


def test_ros_scan_subscriber_selects_scan_entry_from_topic_and_keeps_millimeter_ranges():
    scans = [
        {"name": "scan4", "rame_id": "/scan4_link", "scan": [4020],
         "angle_start": 0.0, "increment": 0.01,
         "range_min": 0.025, "range_max": 30.0},
        {"name": "scan", "rame_id": "scan_link", "scan": [4220, 4210],
         "angle_start": -0.001, "increment": 0.001,
         "range_min": 0.03, "range_max": 50.0},
    ]
    socket = _RosScanSocket([
        {"channel": "ros", "op": "status", "level": "info"},
        {"channel": "ros", "op": "publish", "topic": "/scan", "msg": scans},
    ])
    subscriber = RosScanSubscriber(
        "ws://controller:6060", websocket_module=_RosScanWebSocketModule(socket),
    )
    packet = subscriber.read_packet()
    assert socket.sent == [{
        "channel": "ros", "op": "subscribe_scan", "topic": "/scan",
    }]
    assert packet["scan"] == [4220.0, 4210.0]
    assert packet["source_topic"] == "/scan"
    assert packet["source_name"] == "scan"
    assert packet["source_frame"] == "scan_link"
    assert packet["laser_offset"] == {"x": 0.0, "y": 0.0, "yaw": 0.0}


def test_ros_scan_subscriber_normalizes_standard_ros_ranges_from_meters():
    socket = _RosScanSocket([{
        "channel": "ros", "op": "publish", "topic": "/scan",
        "msg": {"header": {"frame_id": "scan_link"},
                "ranges": [4.22, float("inf")], "angle_min": -0.01,
                "angle_increment": 0.01, "range_min": 0.03, "range_max": 50.0},
    }])
    packet = RosScanSubscriber(
        "ws://controller:6060", websocket_module=_RosScanWebSocketModule(socket),
    ).read_packet()
    assert packet["scan"] == [4220.0, float("inf")]
    assert packet["source_range_unit"] == "m"


def _u_points(distance, *, yaw=math.pi, count=180):
    length, width = 4.2, 2.1
    e_long = np.array((math.cos(yaw), math.sin(yaw)))
    e_left = np.array((-e_long[1], e_long[0]))
    front_center = -distance * e_long
    front_right = front_center - 0.5 * width * e_left
    front_left = front_right + width * e_left
    rear_right = front_right + length * e_long
    rear_left = front_left + length * e_long
    pieces = []
    for start, end in ((front_right, front_left),
                       (front_left, rear_left),
                       (front_right, rear_right)):
        t = np.linspace(0.0, 1.0, count)
        pieces.append(start + t[:, None] * (end - start))
    return np.vstack(pieces)


def _fixed_tracker_config():
    return {
        "front_wall_min_coverage_m": 1.6,
        "front_wall_min_side_coverage_m": 2.5,
        "front_wall_tracking_noise_m": 0.08,
        "front_wall_tracking_timeout_s": 1.0,
        "front_wall_roi_angle_min_deg": -180.0,
        "front_wall_roi_angle_max_deg": 180.0,
        "carriage_model": {
            "length_m": 4.2, "width_m": 2.1,
            "ransac_threshold_m": 0.025,
            "ransac_iterations": 1400,
            "min_line_inliers": 20,
            "min_front_coverage_m": 1.6,
            "min_side_coverage_m": 2.5,
            "orthogonal_tolerance_deg": 8.0,
            "max_rms_error_m": 0.05,
            "min_total_inliers": 120,
            "expected_axis_tolerance_deg": 20.0,
            "side_width_tolerance_m": 0.25,
            "dimension_fit_tolerance_m": 0.1,
        },
    }


def _wall_packet(distance, *, offset=(0.0, 0.0, 0.0), direction=1):
    start = math.radians(-50.0 if direction == 1 else 130.0)
    increment = math.radians(1.0)
    scan = []
    for index in range(101):
        angle = start + index * increment
        # Wall normal is +x for forward and -x for reverse.
        ray_distance = distance / abs(math.cos(angle))
        scan.append(ray_distance * 1000.0)
    return {
        "rame_id": "scan_link",
        "scan": scan,
        "angle_start": start,
        "increment": increment,
        "range_min": 0.05,
        "range_max": 30.0,
        "laserOffset": list(offset),
        "laser_offset": offset,
    }


def test_estimate_front_wall_uses_normal_distance_and_laser_offset():
    packet = _wall_packet(2.1, offset=(0.2, -0.1, 0.0))
    estimate = estimate_front_wall(
        packet, direction=1,
        config={"wall_fit_min_points": 30, "wall_fit_threshold_m": 0.04},
    )
    assert estimate.distance_m == pytest.approx(2.3, abs=0.01)
    assert estimate.angle_error_rad == pytest.approx(0.0, abs=0.01)
    assert estimate.point_count >= 30
    assert estimate.rms_error_m < 0.01


def test_center_ray_averages_projected_depth_without_adding_extrinsic_x():
    packet = _wall_packet(7.3, offset=(0.94, 0.0, 0.0))
    estimate = estimate_front_wall(
        packet, direction=1,
        config={"front_wall_selector": "center_ray",
                "sector_half_angle_deg": 5.0,
                "center_ray_window_deg": 0.75},
    )
    assert estimate.selector == "center_ray"
    assert estimate.distance_m == pytest.approx(7.3, abs=0.02)
    assert estimate.point_count >= 9


def test_patch_plane_fits_at_least_ten_points_and_rejects_outlier_without_offset_x():
    packet = _wall_packet(7.3, offset=(0.94, 0.0, 0.0))
    # One return in the center sector belongs to a foreground object.
    packet["scan"][50] = 2500.0
    estimate = estimate_front_wall(
        packet, direction=1,
        config={
            "front_wall_selector": "patch_plane",
            "sector_half_angle_deg": 5.0,
            "wall_patch_min_points": 10,
            "wall_patch_fit_threshold_m": 0.05,
            "wall_patch_max_rms_m": 0.08,
            "wall_patch_outlier_passes": 1,
        },
    )
    assert estimate.selector == "patch_plane"
    assert estimate.distance_m == pytest.approx(7.3, abs=0.03)
    assert estimate.rejected_count >= 1
    assert estimate.point_count >= 10
    assert estimate.rms_error_m < 0.08


def test_patch_plane_rejects_fewer_than_ten_consistent_points():
    packet = _wall_packet(7.3)
    # Keep only nine rays in the +/-5 degree sector; other ranges become
    # invalid and must not count toward the configured wall patch minimum.
    for index in range(len(packet["scan"])):
        angle = packet["angle_start"] + index * packet["increment"]
        if abs(math.degrees(angle)) <= 5.0 and index % 3 == 0:
            packet["scan"][index] = 0.0
    with pytest.raises(WallDistanceError, match="有效点不足|一致性阈值"):
        estimate_front_wall(packet, config={
            "front_wall_selector": "patch_plane",
            "sector_half_angle_deg": 5.0,
            "wall_patch_min_points": 10,
            "wall_patch_fit_threshold_m": 0.05,
        })


def test_wall_angle_is_diagnostic_only_by_default():
    estimate = estimate_front_wall(
        _wall_packet(2.1, offset=(0.0, 0.0, math.radians(20.0))),
        direction=1,
        config={"wall_fit_min_points": 30, "wall_fit_threshold_m": 0.04},
    )
    assert abs(math.degrees(estimate.angle_error_rad)) > 12.0


def test_wall_angle_can_be_enabled_explicitly():
    with pytest.raises(WallDistanceError, match="角度超限"):
        estimate_front_wall(
            _wall_packet(2.1, offset=(0.0, 0.0, math.radians(20.0))),
            direction=1,
            config={"wall_fit_min_points": 30, "wall_fit_threshold_m": 0.04,
                    "enforce_wall_angle": True, "wall_angle_limit_deg": 12.0},
        )


def test_estimate_front_wall_selects_rear_wall_for_reverse():
    estimate = estimate_front_wall(
        _wall_packet(10.0, direction=-1), direction=-1,
        config={"wall_fit_min_points": 30, "wall_fit_threshold_m": 0.04},
    )
    assert estimate.distance_m == pytest.approx(10.0, abs=0.01)
    assert estimate.normal_x < 0.0


def test_estimate_front_wall_rejects_insufficient_points():
    packet = _wall_packet(2.1)
    packet["scan"] = packet["scan"][:5]
    with pytest.raises(WallDistanceError, match="有效点不足"):
        estimate_front_wall(packet, direction=1,
                            config={"wall_fit_min_points": 30})


def test_fixed_model_tracker_rejects_nearby_distractor(monkeypatch):
    points = _u_points(7.1)
    # A dense line at the old erroneous 1.274 m candidate must not replace the
    # U-shaped garage geometry.
    points = np.vstack((points, np.column_stack((
        np.full(361, 1.274), np.linspace(-3.0, 3.0, 361),
    ))))
    monkeypatch.setattr(mapping_wall, "laser_points_in_body", lambda _packet: points.tolist())
    estimate = FixedModelFrontWallTracker(_fixed_tracker_config()).estimate({}, timestamp=0.0)
    assert estimate.selector == "fixed_model"
    assert estimate.distance_m == pytest.approx(7.1, abs=0.03)
    assert estimate.front_coverage_m >= 1.6
    assert estimate.left_coverage_m >= 2.5
    assert estimate.right_coverage_m >= 2.5


def test_fixed_model_tracker_continuity_rejects_candidate_switch(monkeypatch):
    current = {"distance": 7.1}
    monkeypatch.setattr(
        mapping_wall, "laser_points_in_body",
        lambda _packet: _u_points(current["distance"]).tolist(),
    )
    tracker = FixedModelFrontWallTracker(_fixed_tracker_config())
    first = tracker.estimate({}, timestamp=0.0)
    assert first.distance_m == pytest.approx(7.1, abs=0.03)
    current["distance"] = 6.8
    with pytest.raises(WallDistanceError, match="候选不连续"):
        tracker.estimate({}, speed_m_s=0.0, timestamp=0.1)


class _StatusSocket:
    def __init__(self, distances):
        self.queue = []
        self.distances = list(distances)

    def send(self, payload):
        request = json.loads(payload)
        if request.get("cmd") == "getAgvStatus":
            self.queue.append({
                "cmd": "agvStatus_result",
                "data": {"errorcode": [], "errcode": 0, "movement": 0,
                         "agvSpeed": {"x": 0.0}},
            })
        elif request.get("cmd") == "getLaser":
            distance = self.distances.pop(0) if self.distances else 2.1
            self.queue.append({"cmd": "laser_result",
                               "data": [_wall_packet(distance)]})

    def recv(self):
        return json.dumps(self.queue.pop(0))

    def settimeout(self, _value):
        return None

    def read_scan_packet(self):
        distance = self.distances.pop(0) if self.distances else 2.1
        return _wall_packet(distance)


class _CommandSocket:
    def __init__(self):
        self.commands = []

    def send(self, payload):
        self.commands.append(json.loads(payload))


class _Clock:
    def __init__(self):
        self.value = 0.0

    def __call__(self):
        return self.value

    def sleep(self, seconds):
        self.value += float(seconds)


def test_mapping_controller_sends_forward_speed_then_repeated_zero_stop():
    control = {
        "speed_forward_m_s": 0.12, "speed_backward_m_s": 0.10,
        "max_speed_m_s": 0.20, "distance_tolerance_m": 0.05,
        "angle_tolerance_deg": 4.0, "stable_samples": 2,
        "control_period_s": 0.1, "segment_timeout_s": 3.0,
        "wall_jump_limit_m": 3.0, "wall_fit_min_points": 30,
        "wall_fit_threshold_m": 0.04, "wall_angle_limit_deg": 12.0,
        "sector_half_angle_deg": 70.0, "max_range_m": 30.0,
        "distance_kp": 0.8, "heading_kp": 0.8,
        "odom_correction_gain": 0.25, "max_steering_rad": 0.25,
        "stop_repeats": 1, "command_keepalive": False,
        "straight_line_mode": True,
    }
    status = _StatusSocket([7.3, 5.5, 3.5, 2.1, 2.1, 2.1])
    command = _CommandSocket()
    clock = _Clock()
    controller = WallDistanceMappingController(
        status, {"wall_distance_control": control},
        command_ws=command, scan_reader=status.read_scan_packet,
        sleep=clock.sleep, clock=clock,
    )
    result = controller.run_segment("mapping_s_to_a", 2.1, direction=1)
    assert result.final_distance_m == pytest.approx(2.1, abs=0.01)
    speeds = [item["msg"]["xvel"] for item in command.commands]
    assert any(speed > 0.0 for speed in speeds)
    assert speeds[-1] == 0.0
    assert all(item["msg"]["wheelTheta"] == 0.0 for item in command.commands)


def test_mapping_controller_retries_invalid_initial_wall_scan():
    control = {
        "speed_forward_m_s": 0.12, "speed_backward_m_s": 0.10,
        "max_speed_m_s": 0.20, "distance_tolerance_m": 0.05,
        "stable_samples": 1, "control_period_s": 0.1,
        "segment_timeout_s": 3.0, "wall_invalid_scan_limit": 2,
        "wall_jump_limit_m": 3.0, "wall_fit_min_points": 30,
        "wall_fit_threshold_m": 0.04, "sector_half_angle_deg": 70.0,
        "max_range_m": 30.0, "distance_kp": 0.8,
        "odom_correction_gain": 0.25, "stop_repeats": 1,
        "command_keepalive": False, "straight_line_mode": True,
    }
    status = _StatusSocket([0.01, 2.1, 2.1])
    command = _CommandSocket()
    clock = _Clock()
    controller = WallDistanceMappingController(
        status, {"wall_distance_control": control},
        command_ws=command, scan_reader=status.read_scan_packet,
        sleep=clock.sleep, clock=clock,
    )
    result = controller.run_segment("mapping_s_to_a", 2.1, direction=1)
    assert result.final_distance_m == pytest.approx(2.1, abs=0.01)
