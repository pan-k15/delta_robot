"""Show the robot in RViz and move the arms with sliders (no simulation, no hardware)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description = FindPackageShare('delta_description')
    geometry = PathJoinSubstitution([description, 'config', 'delta_geometry.yaml'])
    urdf = Command(['xacro ', PathJoinSubstitution([description, 'urdf', 'delta.urdf.xacro']),
                    ' geometry_file:=', geometry])
    gui = IfCondition(LaunchConfiguration('gui'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open RViz and sliders'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}]),
        Node(package='delta_description', executable='delta_tf',
             parameters=[{'geometry_file': geometry}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=gui),
        Node(package='rviz2', executable='rviz2', condition=gui, arguments=[
            '-d', PathJoinSubstitution([FindPackageShare('robot_bringup'), 'rviz', 'view.rviz'])]),
    ])
