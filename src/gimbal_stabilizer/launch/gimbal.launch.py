import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('gimbal_stabilizer'),
                       'config', 'gimbal_params.yaml')
    port = LaunchConfiguration('port')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0',
                              description='Serial port of the ESP32 (e.g. /dev/ttyUSB0 or /dev/ttyACM0)'),
        Node(package='gimbal_stabilizer', executable='serial_bridge', name='serial_bridge',
             output='screen', parameters=[cfg, {'port': port}]),
        Node(package='gimbal_stabilizer', executable='attitude_estimator', name='attitude_estimator',
             output='screen', parameters=[cfg]),
        Node(package='gimbal_stabilizer', executable='gimbal_controller', name='gimbal_controller',
             output='screen', parameters=[cfg]),
    ])
