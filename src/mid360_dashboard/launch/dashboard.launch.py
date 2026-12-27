"""One launch for both original backends and the loopback workbench."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, GroupAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackagePrefix
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    obstacle = get_package_share_directory('mid360_obstacle_avoidance')
    scan = get_package_share_directory('mid360_suspended_object_detection')
    defaults = {
        'start_dynamic_input': 'false',
        'start_3d': 'true', 'start_2d': 'false', 'start_driver': 'true',
        'port': '8090', 'lidar_port': '8080', 'scan_port': '8765',
        'ws_url': 'ws://192.168.31.7:6060', 'frame': 'scan4_link',
        'input_topic': '/livox/lidar', 'frame_id': 'livox_frame',
        'params_file': os.path.join(obstacle, 'config', 'obstacle.yaml'),
        # Keep the two physical MID-360 streams separate for the suspended
        # detectors and the second-box safety monitor.
        'lidar_config': os.path.join(obstacle, 'config', 'MID360_board_dual.json'),
        'config': os.path.join(scan, 'config', 'scan_web.yaml'),
        'publish_obstacle': 'true',
        'obstacle_topic': '/mid360_suspended_object_detection/largest_obstacle',
        'display_voxel_size': '0.1', 'web_public_mode': 'false',
    }
    arg = LaunchConfiguration
    def reject_retired_2d(context):
        if arg('start_2d').perform(context).lower() in ('true', '1', 'yes', 'on'):
            raise RuntimeError('旧二维避障已退役，start_2d=true 不再受支持')
        return []

    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()],
        OpaqueFunction(function=reject_retired_2d),
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(obstacle, 'launch', 'mid360_obstacle.launch.py')),
            condition=IfCondition(arg('start_3d')),
            launch_arguments={
                'start_driver': arg('start_driver'), 'start_dynamic_input': 'false',
                'enable_web_editor': 'true',
                'enable_roi_editor': 'false', 'web_host': '127.0.0.1', 'web_port': arg('lidar_port'),
                'params_file': arg('params_file'), 'lidar_config': arg('lidar_config'),
                'input_topic': arg('input_topic'), 'frame_id': arg('frame_id'),
                'web_public_mode': arg('web_public_mode'), 'web_lazy_cloud': 'true',
            }.items())]),
        Node(package='mid360_obstacle_avoidance', executable='mid360_dynamic_input.py',
             output='screen', condition=IfCondition(arg('start_dynamic_input')),
             parameters=[{'controller_url': ParameterValue(arg('ws_url'), value_type=str)}]),
        ExecuteProcess(output='screen', cmd=[
                        PathJoinSubstitution([FindPackagePrefix('mid360_dashboard'),
                                              'lib', 'mid360_dashboard', 'dashboard']),
                        '--port', arg('port'), '--cloud-topic', arg('input_topic'),
                        '--scan-frame', arg('frame'),
                        '--lidar-url', ['http://127.0.0.1:', arg('lidar_port')],
                        '--scan-url', ['http://127.0.0.1:', arg('scan_port')]]),
    ])
