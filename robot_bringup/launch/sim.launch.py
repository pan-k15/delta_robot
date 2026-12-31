"""The whole cell in Gazebo."""
import os
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.actions import OpaqueFunction, SetEnvironmentVariable, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml


def share(package, *path):
    return str(Path(get_package_share_directory(package), *path))


# `gz sim` starts the server and the window as child processes, but a stop signal reaches only the
# parent, which can leave the server running. So stop the whole process group, by force after 4 s.
GAZEBO = """gz sim "$@" & child=$!
stop() {
  trap "" INT TERM; kill -TERM 0
  (sleep 4; kill -KILL 0) > /dev/null 2>&1 &
  wait $child
}
trap stop INT TERM; wait $child"""


def robot_sdf(controllers):
    """Return the robot with the plugins that need paths or belong to the simulation only."""
    sdf = Path(share('delta_description', 'sdf', 'delta.sdf')).read_text()
    parameters = ''.join(f'<parameters>{c}</parameters>' for c in controllers)
    plugins = f"""
    <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
      {parameters}
    </plugin>
    <plugin filename="exact_time" name="robot_simulation::StepTime"/>
    <plugin filename="vacuum_cup" name="robot_simulation::VacuumCup">
      <link>tool_link</link><tip>0 0 -0.055</tip>
    </plugin>
  </model>"""
    return sdf.replace('\n  </model>', plugins, 1)


def record_stream(folder, settings, changes):
    """Save the settings of the item stream, so that it can be replayed; returns the CSV path."""
    folder = Path(folder).expanduser()
    folder.mkdir(parents=True, exist_ok=True)
    name = f'items_{time.strftime("%Y%m%d_%H%M%S")}'
    content = yaml.safe_load(Path(settings).read_text())
    content['/**']['ros__parameters'].update(changes)
    (folder / f'{name}.yaml').write_text(
        f'# Replay: ros2 launch robot_bringup sim.launch.py items_file:={folder}/{name}.yaml\n' +
        yaml.safe_dump(content, sort_keys=False))
    return str(folder / f'{name}.csv')


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    geometry = share('delta_description', 'config', 'delta_geometry.yaml')
    urdf = xacro.process_file(share('delta_description', 'urdf', 'delta.urdf.xacro'), mappings={
        'geometry_file': geometry, 'hardware_plugin': 'gz_ros2_control/GazeboSimSystem'}).toxml()
    sim_time = {'use_sim_time': True}
    controllers = [share('robot_bringup', 'config', f) for f in ('controllers.yaml', 'simulation.yaml')]
    server = [] if arg('gui') == 'true' else ['-s', '--headless-rendering']
    plugins = os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    libraries = os.environ.get('LD_LIBRARY_PATH', '')
    items = {} if arg('rate') == '' else {'rate': float(arg('rate'))}
    if arg('seed'):
        items['seed'] = int(arg('seed'))
    if arg('count'):
        items['count'] = int(arg('count'))
    stream = arg('items_file') or share('robot_simulation', 'config', f'{arg("items")}.yaml')
    log = record_stream(arg('results_dir'), stream, items) if arg('results_dir') else ''
    return [
        ExecuteProcess(
            cmd=['setsid', 'bash', '-c', GAZEBO, 'gazebo', '-r', '-v', '2', *server,
                 share('robot_simulation', 'worlds', 'delta_cell.sdf')],
            name='gazebo', output='screen', on_exit=Shutdown(),
            additional_env={'GZ_SIM_SYSTEM_PLUGIN_PATH': f'{plugins}:{libraries}'}),
        Node(package='ros_gz_bridge', executable='parameter_bridge', parameters=[
            {'config_file': share('robot_bringup', 'config', 'bridge.yaml')}, sim_time]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}, sim_time]),
        Node(package='ros_gz_sim', executable='create', output='log',
             arguments=['-world', 'delta_cell', '-string', robot_sdf(controllers)]),
        Node(package='controller_manager', executable='spawner', parameters=[sim_time],
             arguments=['joint_state_broadcaster', 'arm_controller',
                        '--controller-manager-timeout', '60']),
        Node(package='delta_description', executable='delta_tf',
             parameters=[{'geometry_file': geometry}, sim_time]),
        Node(package='delta_motion', executable='motion_node',
             parameters=[share('delta_motion', 'config', 'motion.yaml'),
                         {'geometry_file': geometry}, sim_time]),
        Node(package='robot_simulation', executable='cell_io',
             parameters=[{'belt_speed': float(arg('belt_speed'))}, sim_time]),
        Node(package='robot_simulation', executable='item_spawner', parameters=[
            stream,
            {'geometry_file': geometry, 'cell_file': share('robot_simulation', 'config', 'cell.yaml'),
             'autostart': arg('autostart') == 'true', 'log_file': log, **items},
            sim_time]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(share('robot_bringup', 'launch', 'tasks.launch.py')),
            launch_arguments={'sim': 'true'}.items(), condition=IfCondition(arg('tasks'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('belt_speed', default_value='0.25', description='m/s, 0 to 0.5'),
        DeclareLaunchArgument('autostart', default_value='true', description='Send items at once'),
        DeclareLaunchArgument('items', default_value='items', choices=['items', 'items_packing', 'items_cycle'],
                              description='Item stream: mixed, small blocks for trays, or 1 kg blocks'),
        DeclareLaunchArgument('items_file', default_value='', description='Your own item stream YAML'),
        DeclareLaunchArgument('rate', default_value='', description='Items per second'),
        DeclareLaunchArgument('seed', default_value='', description='Seed of the item stream'),
        DeclareLaunchArgument('count', default_value='', description='Number of items, 0 = endless'),
        DeclareLaunchArgument('tasks', default_value='true', choices=['true', 'false'],
                              description='Vision, sorting, packing, safety monitor, HTTP API'),
        DeclareLaunchArgument('results_dir', default_value='~/delta_results',
                              description='Folder for the CSV files; empty = none'),
        DeclareLaunchArgument('api', default_value='true', description='Start the HTTP API'),
        DeclareLaunchArgument('api_port', default_value='8000'),
        SetEnvironmentVariable('RCUTILS_COLORIZED_OUTPUT', '0'),
        OpaqueFunction(function=setup),
    ])
