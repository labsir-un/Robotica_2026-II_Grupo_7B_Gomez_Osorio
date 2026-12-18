import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    vision_share = get_package_share_directory('pincher_vision')
    default_config = os.path.join(vision_share, 'config', 'pvc_vision.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_config),
        DeclareLaunchArgument('camera_device', default_value='0'),
        DeclareLaunchArgument('detector_mode', default_value='auto'),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('use_simulated_camera', default_value='false'),
        DeclareLaunchArgument('use_windows_bridge', default_value='true'),
        DeclareLaunchArgument('show_window', default_value='false'),
        Node(
            package='pincher_vision',
            executable='pvc_vision_node',
            name='pvc_vision_node',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'camera_device': LaunchConfiguration('camera_device'),
                    'detector_mode': LaunchConfiguration('detector_mode'),
                    'model_path': LaunchConfiguration('model_path'),
                    'use_simulated_camera': ParameterValue(
                        LaunchConfiguration('use_simulated_camera'),
                        value_type=bool,
                    ),
                    'use_windows_bridge': ParameterValue(
                        LaunchConfiguration('use_windows_bridge'),
                        value_type=bool,
                    ),
                    'show_window': ParameterValue(
                        LaunchConfiguration('show_window'),
                        value_type=bool,
                    ),
                },
            ],
        ),
    ])
