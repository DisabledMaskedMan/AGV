"""Start isolated per-device detectors; the existing driver is managed separately."""
from pathlib import Path
import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(os.environ.get('SUSPENDED_CONFIG_DIR', '/home/neardi/ws_livox/src/mid360_obstacle_avoidance/config'))
    web_script = os.environ.get('SUSPENDED_WEB_SCRIPT', '/home/neardi/ws_livox/install/mid360_obstacle_avoidance/lib/mid360_obstacle_avoidance/mid360_web_editor.py')
    port_offset = int(os.environ.get('SUSPENDED_PORT_OFFSET', '0'))
    nodes = []
    for ip, port, topic in (
        ('143', 8081, '/livox/lidar'),
        ('110', 8082, '/livox/lidar_192_168_1_110'),
    ):
        name = 'suspended_' + ip
        config = str(root / (name + '.yaml'))
        nodes.append(Node(package='mid360_obstacle_avoidance', executable='mid360_obstacle_node',
            name=name, output='screen', parameters=[config, {'input_topic': topic,
                'roi_config_file': config, 'enable_web_editor': True,
                'detection_enabled_on_start': False}]))
        nodes.append(ExecuteProcess(output='screen', respawn=True, respawn_delay=2.0, cmd=['/usr/bin/python3',
            web_script,
            '--ros-args', '-r', '__node:=suspended_web_' + ip, '-p', 'web_host:=127.0.0.1',
            '-p', 'web_port:=' + str(port + port_offset), '-p', 'detector_prefix:=/' + name,
            '-p', 'web_ros_recovery:=true', '-p', 'web_lazy_cloud:=true']))
    return LaunchDescription(nodes)
