"""Real robot, or mock drives with mock:=true: homes the arms, then serves /pick_place."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def share(package, *path):
    return PathJoinSubstitution([FindPackageShare(package), *path])


def generate_launch_description():
    geometry = share('delta_description', 'config', 'delta_geometry.yaml')
    urdf = Command([
        'xacro ', share('delta_description', 'urdf', 'delta.urdf.xacro'),
        ' geometry_file:=', geometry,
        ' hardware_plugin:=robot_arm_hardware/DeltaSystem',
        ' drive_file:=', share('robot_arm_hardware', 'config', 'delta.yaml'),
        ' mock:=', LaunchConfiguration('mock'),
        ' vacuum_io:=', LaunchConfiguration('vacuum_io')])
    return LaunchDescription([
        DeclareLaunchArgument('mock', default_value='false', choices=['true', 'false'],
                              description='Simulated drives instead of the EtherCAT bus'),
        DeclareLaunchArgument('vacuum_io', default_value='true', choices=['true', 'false'],
                              description='Vacuum valve and sensor on the drive bus'),
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false'],
                              description='Open RViz'),
        DeclareLaunchArgument('tasks', default_value='true', choices=['true', 'false'],
                              description='Vision, sorting, packing, safety monitor, HTTP API'),
        DeclareLaunchArgument('results_dir', default_value='~/delta_results'),
        DeclareLaunchArgument('api', default_value='true'),
        DeclareLaunchArgument('api_port', default_value='8000'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}]),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[share('robot_bringup', 'config', 'controllers.yaml')]),
        # Homing comes first and takes about 10 s, so the controllers wait longer than usual.
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', 'arm_controller',
                        '--controller-manager-timeout', '90', '--switch-timeout', '90',
                        '--service-call-timeout', '90']),
        Node(package='delta_description', executable='delta_tf',
             parameters=[{'geometry_file': geometry}]),
        Node(package='delta_motion', executable='motion_node',
             parameters=[share('delta_motion', 'config', 'motion.yaml'),
                         {'geometry_file': geometry}]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('gui')),
             arguments=['-d', share('robot_bringup', 'rviz', 'view.rviz')]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(share('robot_bringup', 'launch', 'tasks.launch.py')),
            launch_arguments={'sim': 'false'}.items(),
            condition=IfCondition(LaunchConfiguration('tasks'))),
    ])
