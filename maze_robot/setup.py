from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'maze_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TODO',
    maintainer_email='todo@example.com',
    description='EEL5661 final project: TurtleBot 4 maze navigation and target finding.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Add one line per node: '<executable name> = maze_robot.<module>:main'
            'template_node = maze_robot.template_node:main',
            'lidar_node = maze_robot.lidar_node:main',
            'slam_node = maze_robot.slam_node:main',
            'camera_node = maze_robot.camera_node:main',
            'planner_node = maze_robot.planner_node:main',
            'controller_node = maze_robot.controller_node:main',
        ],
    },
)
