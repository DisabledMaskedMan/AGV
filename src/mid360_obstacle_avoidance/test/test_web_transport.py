"""Recover a replaced FastDDS receive port without detector commands."""
import asyncio
import importlib.util
import os
from pathlib import Path
from unittest.mock import Mock, call, patch

import pytest

script = os.environ.get('MID360_WEB_SCRIPT', str(Path(__file__).resolve().parents[1]/'scripts/mid360_web_editor.py'))
spec = importlib.util.spec_from_file_location('transport_web', script)
web = importlib.util.module_from_spec(spec)
spec.loader.exec_module(web)


def test_only_owned_receive_port_mappings_are_checked(tmp_path):
    proc = tmp_path/'proc'
    (proc/'fd').mkdir(parents=True)
    (proc/'fd'/'1').symlink_to('/dev/shm/fastrtps_port7429_el')
    (proc/'fd'/'2').symlink_to('/dev/shm/fastrtps_other_el')
    (proc/'fd'/'3').symlink_to('/dev/shm/fastrtps_port7009_el (deleted)')
    (proc/'maps').write_text(
        '1-2 rw-s 0 00:18 6022 /dev/shm/fastrtps_port7429 (deleted)\n'
        '2-3 rw-s 0 00:18 9022 /dev/shm/fastrtps_port7435\n'
        '3-4 rw-s 0 00:18 1234 /dev/shm/fastrtps_port7009\n')
    assert web.owned_shm_ports(proc) == {
        '/dev/shm/fastrtps_port7429': 6022, '/dev/shm/fastrtps_port7009': 1234}


def test_missing_or_replaced_inode_detected_without_touching_files(tmp_path):
    path = tmp_path/'port'; path.write_text('original')
    ports = {str(path): path.stat().st_ino}
    assert web.changed_shm_ports(ports) == ()
    replacement = tmp_path/'new'; replacement.write_text('replacement')
    replacement.replace(path)
    assert web.changed_shm_ports(ports) == (str(path),)
    assert path.read_text() == 'replacement'
    path.unlink()
    assert web.changed_shm_ports(ports) == (str(path),)


def test_watch_requires_two_matching_observations():
    sleeps = []; recovered = []
    async def tick(seconds): sleeps.append(seconds)
    with patch.object(web, 'owned_shm_ports', return_value={'port': 1}), \
         patch.object(web, 'changed_shm_ports', return_value=('port',)), \
         patch.object(web.asyncio, 'sleep', side_effect=tick), \
         patch.object(web, 'recover_web_process', side_effect=lambda *a: recovered.append(a)):
        asyncio.run(web.watch_ros_transport(object()))
    assert sleeps == [2., 2.] and len(recovered) == 1


def test_watch_ignores_port_that_remapped_before_confirmation():
    class Done(Exception): pass
    count = 0
    async def tick(seconds):
        nonlocal count
        count += 1
        if count == 3: raise Done
    with patch.object(web, 'owned_shm_ports', return_value={}), \
         patch.object(web, 'changed_shm_ports', side_effect=[('old',), (), ()]), \
         patch.object(web.asyncio, 'sleep', side_effect=tick), \
         patch.object(web, 'recover_web_process') as recover:
        with pytest.raises(Done): asyncio.run(web.watch_ros_transport(object()))
        recover.assert_not_called()


def test_recovery_only_logs_and_exits():
    class Exit(Exception): pass
    bridge = Mock()
    with patch.object(web.os, '_exit', side_effect=Exit) as terminate:
        with pytest.raises(Exit): web.recover_web_process(bridge, 'test transport')
    terminate.assert_called_once_with(75)
    assert bridge.mock_calls == [
        call.get_logger(),
        call.get_logger().error(
            'WEB_ROS_RECOVERY: test transport; restarting web bridge only')]


def test_real_web_process_recovers_replaced_port_under_launch(tmp_path):
    """Fault injection uses a private file, never a live FastDDS port."""
    import json
    import signal
    import socket
    import subprocess
    import time
    import urllib.request
    import aiohttp
    import rclpy
    from rclpy.context import Context
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import Bool
    from mid360_obstacle_avoidance.msg import ObstacleStatus
    import struct
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0)); port = probe.getsockname()[1]
    shm = tmp_path/'private_port'; shm.write_text('before')
    starts = tmp_path/'starts'
    child = tmp_path/'bridge.py'
    child.write_text(
        'import importlib.util, os\n'
        f'spec=importlib.util.spec_from_file_location("bridge", {script!r})\n'
        'w=importlib.util.module_from_spec(spec); spec.loader.exec_module(w)\n'
        f'with open({str(starts)!r}, "a") as f: f.write(str(os.getpid())+"\\n")\n'
        # Cache this process's mapping, just as /proc/self/maps does.
        f'inode=os.stat({str(shm)!r}).st_ino\n'
        f'w.owned_shm_ports=lambda: {{{str(shm)!r}: inode}}\n'
        'w.main()\n')
    launch_file = tmp_path/'web.launch.py'
    launch_file.write_text(
        'from launch import LaunchDescription\nfrom launch.actions import ExecuteProcess\n'
        'def generate_launch_description():\n'
        f' return LaunchDescription([ExecuteProcess(cmd=["/usr/bin/python3", {str(child)!r}, '
        f'"--ros-args", "-p", "web_port:={port}", "-p", "web_ros_recovery:=true"], '
        'respawn=True, respawn_delay=2.0, output="screen")])\n')
    env = os.environ.copy(); env['ROS_DOMAIN_ID'] = '219'
    context = Context(); rclpy.init(context=context, domain_id=219)
    node = rclpy.create_node('web_recovery_test_input', context=context)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status_pub = node.create_publisher(ObstacleStatus, '/mid360_obstacle_avoidance/status', latched)
    enabled_pub = node.create_publisher(Bool, '/mid360_obstacle_avoidance/detection_enabled', latched)
    cloud_pub = node.create_publisher(PointCloud2, '/mid360_obstacle_avoidance/pointcloud',
        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    async def fresh_state(stamp):
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(f'http://127.0.0.1:{port}/ws') as ws:
                deadline = time.monotonic()+8
                cloud = PointCloud2(height=1, width=1, point_step=12, row_step=12,
                    fields=[PointField(name=name, offset=i*4, datatype=7, count=1)
                            for i, name in enumerate('xyz')], data=struct.pack('<fff', 1., 2., 3.))
                cloud.header.stamp.sec = stamp; cloud.header.frame_id = 'livox_frame'
                status = ObstacleStatus(data_valid=True); status.header = cloud.header
                while time.monotonic()<deadline:
                    status_pub.publish(status); enabled_pub.publish(Bool(data=False)); cloud_pub.publish(cloud)
                    message = await ws.receive(timeout=2)
                    value = json.loads(message.data)
                    if value.get('type') != 'state': continue
                    received = value.get('cloud')
                    if received and received['sec'] == stamp:
                        assert received['age'] < 1
                        assert value['status']['header']['stamp']['sec'] == stamp
                        assert value['status']['age'] < 1
                        return value
                pytest.fail('ROS callbacks did not resume after web recovery')
    with (tmp_path/'launch.log').open('w+') as log:
        process = subprocess.Popen(['/opt/ros/jazzy/bin/ros2', 'launch', str(launch_file)],
            env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        def until(check, timeout=15):
            end = time.monotonic()+timeout
            while time.monotonic()<end:
                assert process.poll() is None
                try:
                    if check(): return
                except (OSError, ValueError): pass
                time.sleep(.1)
            log.seek(0); pytest.fail(log.read())
        def ready():
            return urllib.request.urlopen(f'http://127.0.0.1:{port}/', timeout=.2).status == 200
        try:
            until(ready); first = starts.read_text().splitlines()[0]
            # An empty/paused ROS input must not cause timeout restarts.
            time.sleep(4.5)
            assert starts.read_text().splitlines() == [first]
            assert asyncio.run(fresh_state(101))['type'] == 'state'
            new = tmp_path/'replacement'; new.write_text('after'); new.replace(shm)
            until(lambda: len(starts.read_text().splitlines()) == 2)
            until(ready)
            assert starts.read_text().splitlines()[1] != first
            assert asyncio.run(fresh_state(202))['type'] == 'state'
            assert shm.read_text() == 'after'
        finally:
            os.killpg(process.pid, signal.SIGINT)
            try: process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL); process.wait(timeout=3)
            node.destroy_node(); context.shutdown()
