"""Exercise detection control against a temporary server and synthetic scans."""
import argparse
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.board_verify import Replay, request, stop, wait_ready


def await_state(port, predicate, timeout=7):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        state = request(port)
        if predicate(state):
            return state
        time.sleep(0.05)
    raise AssertionError("condition not met: " + str({k: state.get(k) for k in
        ('status', 'valid_count', 'roi_count', 'objects', 'config', 'frame')}))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--binary', required=True)
    parser.add_argument('--ros', action='store_true')
    args = parser.parse_args()
    scan = {"rame_id": "/scan_link", "name": "synthetic", "scan": [0] * 6000,
            "angle_start": -math.pi, "increment": 2 * math.pi / 6000,
            "range_min": 0.03, "range_max": 50, "timeoutSec": 0}
    for index in range(-45, 46):
        scan['scan'][3000 + index] = 2000 if index % 2 else 2100
    packet = {"channel": "ros", "op": "publish", "topic": "/scan", "msg": [scan]}
    replay = Replay([{"raw": json.dumps(packet), "delay": 0.05}])
    with socket.socket() as listener:
        listener.bind(('127.0.0.1', 0))
        port = listener.getsockname()[1]
    command = [args.binary, '--ws-url', f'ws://127.0.0.1:{replay.port}',
               '--frame', 'scan_link', '--port', str(port)]
    if args.ros:
        import rclpy
        from mid360_suspended_object_detection.msg import LargestObstacle
        rclpy.init()
        node = rclpy.create_node('scan2d_control_test')
        messages = []
        node.create_subscription(LargestObstacle, '/scan2d_control_test/obstacle', messages.append, 10)
        command += ['--ros-args', '-p', 'obstacle_topic:=/scan2d_control_test/obstacle']
    process = subprocess.Popen(command,
                               cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        initial = wait_ready(port, process)
        assert initial['detection_enabled'] is True
        request(port, '/api/config', {'min_x': -3, 'max_x': 5,
                                      'min_cluster_points': 1, 'min_width': 0,
                                      'min_depth': 0, 'cluster_distance': 0.2})
        found = await_state(port, lambda s: s['status'] == 'detected')
        assert found['largest_obstacle'] and found['objects']
        assert request(port, '/api/detection', {'enabled': False})['enabled'] is False
        paused = await_state(port, lambda s: s['status'] == 'paused' and s['valid_count'] > 0)
        assert paused['detection_enabled'] is False and not paused['detected']
        assert paused['largest_obstacle'] is None and not paused['objects'] and paused['points']
        if args.ros:
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if messages and messages[-1].status == 'paused':
                    break
            else:
                raise AssertionError('ROS paused message not received')
            assert not messages[-1].data_valid and not messages[-1].detected
        bad = Request(f'http://127.0.0.1:{port}/api/detection', data=b'{"enabled":"true"}',
                      headers={'Content-Type': 'application/json'})
        try:
            urlopen(bad, timeout=3)
            raise AssertionError('non-boolean control accepted')
        except HTTPError as error:
            assert error.code == 400
        cross = Request(f'http://127.0.0.1:{port}/api/detection', data=b'{"enabled":true}',
                        headers={'Content-Type': 'application/json', 'Origin': 'http://example.invalid'})
        try:
            urlopen(cross, timeout=3)
            raise AssertionError('cross-origin control accepted')
        except HTTPError as error:
            assert error.code == 403
        assert request(port)['detection_enabled'] is False
        assert request(port, '/api/detection', {'enabled': True})['enabled'] is True
        resumed = await_state(port, lambda s: s['status'] == 'detected')
        assert resumed['detection_enabled'] is True and resumed['largest_obstacle']
        if args.ros:
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if messages and messages[-1].status == 'detected' and messages[-1].data_valid:
                    break
            else:
                raise AssertionError('ROS detected message not received after resume')
        print('CONTROL_INTEGRATION_PASSED: detected -> paused with points -> resumed; invalid/cross-origin rejected')
    finally:
        stop(process)
        replay.close()
        if args.ros:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
