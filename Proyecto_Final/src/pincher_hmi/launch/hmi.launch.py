import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    assembly_share = get_package_share_directory('pincher_pvc_assembly')
    system_launch = PythonLaunchDescriptionSource(
        os.path.join(assembly_share, 'launch', 'pvc_assembly_system.launch.py')
    )

    return LaunchDescription([
        DeclareLaunchArgument('standalone', default_value='false'),
        DeclareLaunchArgument('start_controller', default_value='true'),
        DeclareLaunchArgument('use_hardware', default_value='false'),
        DeclareLaunchArgument('port', default_value='/dev/ttyDXL'),
        DeclareLaunchArgument('camera_device', default_value='/dev/video0'),
        DeclareLaunchArgument('use_simulated_camera', default_value='false'),
        DeclareLaunchArgument('use_windows_bridge', default_value='false'),
        DeclareLaunchArgument('start_rviz', default_value='true'),

        # Modo completo: lanza sistema completo con HMI común
        IncludeLaunchDescription(
            system_launch,
            condition=IfCondition(LaunchConfiguration('standalone')),
            launch_arguments={
                'start_controller': LaunchConfiguration('start_controller'),
                'use_hardware': LaunchConfiguration('use_hardware'),
                'port': LaunchConfiguration('port'),
                'camera_device': LaunchConfiguration('camera_device'),
                'use_simulated_camera': LaunchConfiguration('use_simulated_camera'),
                'use_windows_bridge': LaunchConfiguration('use_windows_bridge'),
                'start_rviz': LaunchConfiguration('start_rviz'),
                'start_hmi': 'false',
            }.items(),
        ),

        Node(
            package='pincher_hmi',
            executable='hmi_gui',
            name='pincher_hmi',
            output='screen',
        ),
    ])
