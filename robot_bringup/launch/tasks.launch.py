"""Vision, sorting, packing, safety monitor and HTTP API; included by sim and hardware."""
from importlib.util import find_spec
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def share(package, *path):
    return str(Path(get_package_share_directory(package), *path))


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    sim = arg('sim') == 'true'
    settings = [share('robot_tasks', 'config', f)
                for f in (['tasks.yaml', 'tasks_sim.yaml'] if sim else ['tasks.yaml'])]
    files = {'geometry_file': share('delta_description', 'config', 'delta_geometry.yaml'),
             'cell_file': share('robot_simulation', 'config', 'cell.yaml'),
             'calibration_file': share('robot_tasks', 'config', 'camera.yaml'),
             'results_dir': arg('results_dir'), 'use_sim_time': sim}
    names = ['vision_node', 'sort_picker', 'tray_packer', 'safety_monitor']
    out = []
    if arg('api') == 'true':
        missing = [m for m in ('fastapi', 'uvicorn', 'pydantic') if find_spec(m) is None]
        if missing:
            out.append(LogInfo(msg=f'The HTTP API is off: {", ".join(missing)} not installed. Run '
                                   'sudo apt install python3-fastapi python3-uvicorn'))
        else:
            names.append('mission_api')
    for name in names:
        extra = {'port': int(arg('api_port'))} if name == 'mission_api' else {}
        out.append(Node(package='robot_tasks', executable=name, name=name, output='screen',
                        remappings=[('/clock', '/cell/clock')] if sim else [],  # at 100 Hz
                        parameters=[*settings, files, extra]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false', description='Simulation time and sensors'),
        DeclareLaunchArgument('api', default_value='true', description='Start the HTTP API'),
        DeclareLaunchArgument('api_port', default_value='8000'),
        DeclareLaunchArgument('results_dir', default_value='~/delta_results',
                              description='Folder for the CSV files; empty = none'),
        OpaqueFunction(function=setup),
    ])
