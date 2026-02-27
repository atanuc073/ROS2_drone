from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'drone_control_py'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Install config files (waypoints.yaml) so the node can find them
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='atanuc73',
    maintainer_email='atanuc73@todo.todo',
    description='Drone control package with waypoint mission planner',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'takeoff_node = drone_control_py.takeoff_node:main',
            'waypoint_mission = drone_control_py.waypoint_mission_node:main',
        ],
    },
)

