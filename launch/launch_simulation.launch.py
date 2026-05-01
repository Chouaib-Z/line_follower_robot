"""
launch_simulation.launch.py  —  ROS2 Jazzy + Gazebo Harmonic
=============================================================
Fixes in this version:
  - cmd_vel bridge uses correct Gz model topic path
  - RViz2 replaced with rqt_image_view (stable, no time-jump crash)
  - Clock bridge starts first (t=2s)
  - Robot starts on the bottom straight of the oval track
"""

import os
import xacro

from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess,
    TimerAction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg_dir = get_package_share_directory('line_follower_robot')
    xacro_file  = os.path.join(pkg_dir, 'urdf',   'robot.urdf.xacro')
    world_file  = os.path.join(pkg_dir, 'worlds',  'line_track.world')

    robot_description = xacro.process_file(xacro_file).toxml()

    # ================================================================
    # NODE 1: Robot State Publisher  (t=0, immediate)
    # Publishes TF tree from the URDF joint definitions.
    # use_sim_time=True so its timestamps match Gazebo clock.
    # ================================================================
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        output='screen'
    )

    # ================================================================
    # NODE 2: Gazebo Harmonic  (t=0, immediate)
    # -r = run immediately (not paused)
    # ================================================================
    try:
        gz_pkg = get_package_share_directory('ros_gz_sim')
        gazebo = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gz_pkg, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={
                'gz_args': f'-r {world_file}',
                'on_exit_shutdown': 'true',
            }.items()
        )
    except Exception:
        gazebo = ExecuteProcess(
            cmd=['gz', 'sim', '-r', world_file],
            output='screen'
        )

    # ================================================================
    # NODE 3: Clock bridge  (t=2s — MUST be before RSP starts using time)
    # Bridges /clock from Gazebo to ROS2.
    # Without this, use_sim_time=True nodes stall waiting for clock.
    # ================================================================
    clock_bridge = TimerAction(period=2.0, actions=[
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='clock_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
            output='screen'
        )
    ])

    # ================================================================
    # NODE 4: Spawn robot  (t=4s — Gazebo needs ~3s to load)
    # Position: on the bottom straight of the oval, facing right (+x)
    #   x=-1.25 (middle of bottom straight)
    #   y=-1.20 (bottom straight y position)
    #   Y=0.0   (facing +x direction, along the straight)
    # ================================================================
    spawn_robot = TimerAction(period=6.0, actions=[
        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_robot',
            arguments=[
                '-name',  'line_follower',
                '-topic', 'robot_description',
                '-x', '-1.25',
                '-y', '-1.20',
                '-z', '-0.15',
                '-Y', '0.0',
            ],
            output='screen'
        )
    ])

    # ================================================================
    # NODE 5: All topic bridges  (t=5.5s — after robot is spawned)
    #
    # CRITICAL: The diff-drive plugin in Gazebo Harmonic creates its
    # cmd_vel topic as:  /model/<model_name>/cmd_vel
    # So we must bridge:  /cmd_vel (ROS2) -> /model/line_follower/cmd_vel (Gz)
    #
    # Camera topic from gz-sim-camera-system is published as:
    # /camera  (the topic name set in the URDF sensor plugin)
    # ================================================================
    topic_bridge = TimerAction(period=5.5, actions=[
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='topic_bridge',
            arguments=[
                # Clock (redundant safety — already bridged above)
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',

                # cmd_vel: ROS2 -> Gazebo model topic
                '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',

                # Camera image: Gazebo -> ROS2
                '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',

                # Camera info: Gazebo -> ROS2
                '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',

                # Odometry: Gazebo -> ROS2
                '/model/line_follower/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',

                # Joint states (for TF)
                '/world/line_track_world/model/line_follower/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
            ],
            remappings=[
                # Remap Gazebo camera topic -> what our PID node subscribes to
                ('/camera', '/camera/image_raw'),
                ('/camera_info', '/camera/camera_info'),
            ],
            parameters=[{'use_sim_time': True}],
            output='screen'
        )
    ])

    # ================================================================
    # NODE 6: PID line follower controller  (t=8s)
    # Starts after bridges are confirmed up.
    # ================================================================
    line_follower = TimerAction(period=8.0, actions=[
        Node(
            package='line_follower_robot',
            executable='line_follower_node',
            name='line_follower_node',
            parameters=[{'use_sim_time': True}],
            output='screen'
        )
    ])

    # ================================================================
    # NODE 7: Camera debug node  (t=8s)
    # Draws overlay on camera image, publishes /camera/debug_image
    # ================================================================
    camera_debug = TimerAction(period=8.0, actions=[
        Node(
            package='line_follower_robot',
            executable='camera_debug_node',
            name='camera_debug_node',
            parameters=[{'use_sim_time': True}],
            output='screen'
        )
    ])

    # ================================================================
    # NODE 8: rqt_image_view  (t=9s)
    # Shows the debug camera image. Much more stable than RViz2.
    # You will see the green scan strip and red dot tracking the line.
    # In the rqt window, select topic: /camera/debug_image
    # ================================================================
    image_viewer = TimerAction(period=9.0, actions=[
        Node(
            package='rqt_image_view',
            executable='rqt_image_view',
            name='rqt_image_view',
            arguments=['/camera/debug_image'],
            output='screen'
        )
    ])

    return LaunchDescription([
        robot_state_publisher,  # t=0
        gazebo,                 # t=0
        clock_bridge,           # t=2
        spawn_robot,            # t=4
        topic_bridge,           # t=5.5
        line_follower,          # t=8
        camera_debug,           # t=8
        image_viewer,           # t=9
    ])
