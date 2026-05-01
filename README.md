# Line Follower Robot — ROS2 + Gazebo Harmonic

A simulated differential-drive robot that follows a black line using camera vision and a PID controller.

**Stack:** ROS2 Jazzy · Gazebo Harmonic · OpenCV · Python

## How it works

1. A downward-facing camera sees the black line on the floor
2. OpenCV thresholds the image to find the line center position
3. A PID controller calculates steering correction based on the error
4. Velocity commands drive the differential-drive wheels

## Prerequisites

    sudo apt install ros-jazzy-ros-gz ros-jazzy-ros-gz-bridge ros-jazzy-cv-bridge ros-jazzy-rqt-image-view

## Build and run

    cd ~/ros2_ws
    colcon build --packages-select line_follower_robot
    source install/setup.bash
    ros2 launch line_follower_robot launch_simulation.launch.py

## Package structure

    line_follower_robot/
    ├── urdf/robot.urdf.xacro               # Robot description (body, wheels, camera)
    ├── worlds/line_track.world             # Gazebo oval track world
    ├── launch/launch_simulation.launch.py  # Starts everything
    ├── config/line_follower.rviz           # RViz2 configuration
    └── line_follower_robot/
        ├── line_follower_node.py           # PID controller node
        └── camera_debug_node.py            # Camera visualization node

## PID Tuning

Edit line_follower_node.py to adjust the controller gains:

    self.Kp = 0.008   # Proportional — main correction strength
    self.Ki = 0.0001  # Integral     — fixes steady drift
    self.Kd = 0.003   # Derivative   — prevents oscillation
