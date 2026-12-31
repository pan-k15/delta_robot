from glob import glob

from setuptools import find_packages, setup

package_name = 'robot_tasks'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pan',
    maintainer_email='pan@todo.todo',
    description='Vision, sorting, tray packing, safety monitor and HTTP API.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'vision_node = robot_tasks.vision_node:main',
        'sort_picker = robot_tasks.sort_picker:main',
        'tray_packer = robot_tasks.tray_packer:main',
        'safety_monitor = robot_tasks.safety_monitor:main',
        'benchmark = robot_tasks.benchmark:main',
        'mission_api = robot_tasks.mission_api:main',
    ]},
)
