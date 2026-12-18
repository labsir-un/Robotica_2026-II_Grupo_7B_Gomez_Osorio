import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    control_share = get_package_share_directory('pincher_control')
    vision_share = get_package_share_directory('pincher_vision')
    assembly_share = get_package_share_directory('pincher_pvc_assembly')

    pincher_system_launch = PythonLaunchDescriptionSource(
        os.path.join(control_share, 'launch', 'pincher_system.launch.py')
    )
    vision_launch = PythonLaunchDescriptionSource(
        os.path.join(vision_share, 'launch', 'pvc_vision.launch.py')
    )
    default_assembly_config = os.path.join(assembly_share, 'config', 'pvc_assembly.yaml')

    return LaunchDescription([
        # start_controller:=false permite conectarse a un pincher_controller ya lanzado (como Lab_5.py)
        DeclareLaunchArgument('start_controller', default_value='true'),
        DeclareLaunchArgument('use_hardware', default_value='false'),
        DeclareLaunchArgument('motor_model', default_value='ax12a'),
        DeclareLaunchArgument('port', default_value='/dev/ttyDXL'),
        DeclareLaunchArgument('baudrate', default_value='1000000'),
        DeclareLaunchArgument('use_meshes', default_value='true'),
        DeclareLaunchArgument('start_rviz', default_value='true'),
        DeclareLaunchArgument('start_hmi', default_value='true'),
        DeclareLaunchArgument('camera_device', default_value='/dev/video0'),
        DeclareLaunchArgument('detector_mode', default_value='auto'),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('use_simulated_camera', default_value='false'),
        DeclareLaunchArgument('use_windows_bridge', default_value='false'),
        DeclareLaunchArgument('show_vision_window', default_value='false'),
        DeclareLaunchArgument('assembly_params_file', default_value=default_assembly_config),
        DeclareLaunchArgument('auto_cycle', default_value='false'),
        DeclareLaunchArgument('default_mode', default_value='E'),
        DeclareLaunchArgument('default_recipe', default_value='E2'),

        # 1. Controlador pincher_controller (control_servo) + URDF + RViz2 (opcional si ya corre aparte)
        IncludeLaunchDescription(
            pincher_system_launch,
            condition=IfCondition(LaunchConfiguration('start_controller')),
            launch_arguments={
                'use_hardware': LaunchConfiguration('use_hardware'),
                'motor_model': LaunchConfiguration('motor_model'),
                'port': LaunchConfiguration('port'),
                'baudrate': LaunchConfiguration('baudrate'),
                'home_on_startup': 'false',
                'start_gui': 'false',
                'start_rviz': LaunchConfiguration('start_rviz'),
                'use_meshes': LaunchConfiguration('use_meshes'),
            }.items(),
        ),

        # 2. Nodo de Visión Artificial EN DIRECTO (4 clases PVC)
        IncludeLaunchDescription(
            vision_launch,
            launch_arguments={
                'camera_device': LaunchConfiguration('camera_device'),
                'detector_mode': LaunchConfiguration('detector_mode'),
                'model_path': LaunchConfiguration('model_path'),
                'use_simulated_camera': LaunchConfiguration('use_simulated_camera'),
                'use_windows_bridge': LaunchConfiguration('use_windows_bridge'),
                'show_window': LaunchConfiguration('show_vision_window'),
            }.items(),
        ),

        # 3. Nodo Estación 3 (Sistema Lab_5.py + pincher_controller + Motoman MH6 asumido OK)
        Node(
            package='pincher_pvc_assembly',
            executable='pvc_assembly_node',
            name='pvc_assembly_node',
            output='screen',
            parameters=[
                LaunchConfiguration('assembly_params_file'),
                {
                    'auto_cycle': ParameterValue(
                        LaunchConfiguration('auto_cycle'),
                        value_type=bool,
                    ),
                    'default_mode': LaunchConfiguration('default_mode'),
                    'default_recipe': LaunchConfiguration('default_recipe'),
                },
            ],
        ),

        # 4. Interfaz HMI Común de Línea en PyQt6
        Node(
            package='pincher_hmi',
            executable='hmi_gui',
            name='pincher_hmi',
            output='screen',
            condition=IfCondition(LaunchConfiguration('start_hmi')),
        ),
    ])
