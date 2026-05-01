"""
setup.py
========
This file is used by Python's setuptools to install our Python package.
For ROS2, it works together with CMakeLists.txt to register our nodes.

The 'entry_points' section is the most important part:
It tells ROS2 what command to run when you do:
    ros2 run line_follower_robot line_follower_node
                                  ^^^^^^^^^^^^^^^^^
                                  This name maps to the entry point below
"""

from setuptools import setup, find_packages

package_name = 'line_follower_robot'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # Required by ROS2 ament build system
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Student',
    maintainer_email='student@university.edu',
    description='Line following robot with PID control',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Format: 'command_name = package.module:function'
            # 'ros2 run line_follower_robot line_follower_node'
            #   → runs line_follower_node.py's main() function
            'line_follower_node = line_follower_robot.line_follower_node:main',
            'camera_debug_node  = line_follower_robot.camera_debug_node:main',
        ],
    },
)
