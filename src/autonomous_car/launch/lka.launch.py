#!/usr/bin/env python3
"""
lka.launch.py
=============
Launches:
  1. Gazebo Harmonic with lka_world.sdf
  2. ros_gz_bridge — bridges camera, odom, cmd_vel, lidar
  3. LKA node (lane following algorithm)
  4. GUI node (dashboard)

After launch:
  - Spawn LKA car via GUI "SPAWN LKA CAR" button
    OR manually:
      ros2 run autonomous_car spawn_car_ns --ros-args -p ns:=lka_car -p x:=-4.0 -p y:=0.0 -p z:=0.15 -p world:=lka_world
  - Click "START LKA" in GUI

Topic bridges (Gazebo → ROS2):
  /lka_car/camera/image_raw   (sensor_msgs/Image)
  /lka_car/odom               (nav_msgs/Odometry)
  /lka_car/cmd_vel            (geometry_msgs/Twist, bidirectional)
  /lka_car/lidar_range        (sensor_msgs/LaserScan)
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    pkg    = get_package_share_directory('autonomous_car')
    world  = os.path.join(pkg, 'worlds', 'lka_world.sdf')

    # ── 1. Gazebo ─────────────────────────────────────────────────────────────
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world],
        output='screen',
    )

    # ── 2. ROS-GZ Bridge ─────────────────────────────────────────────────────
    # Bridge for LKA car topics
    bridge_lka = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='bridge_lka',
        output='screen',
        arguments=[
            # Camera image: Gazebo → ROS2
            '/lka_car/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            # Odometry: Gazebo → ROS2
            '/lka_car/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            # cmd_vel: ROS2 → Gazebo
            '/lka_car/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            # LiDAR: Gazebo → ROS2
            '/lka_car/lidar_range@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            # ToF sensors: Gazebo → ROS2
            '/lka_car/tof_left@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/lka_car/tof_right@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ],
    )

    # Bridge for AEB/ACC car topics (included in lka_world)
    bridge_aeb_acc = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='bridge_aeb_acc',
        output='screen',
        arguments=[
            '/ego_aeb/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/ego_aeb/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/ego_aeb/lidar_range@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/ego_aeb/tof_left@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/ego_aeb/tof_right@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/ego_acc/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/ego_acc/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/ego_acc/lidar_range@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/lead_vehicle/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/lead_vehicle/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
    )

    # ── 3. LKA Node ───────────────────────────────────────────────────────────
    # Delayed to allow Gazebo to fully start
    lka_node = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='aeb_acc',
                executable='lka_node',
                name='lka_node',
                output='screen',
                parameters=[{'use_sim_time': True}],
            )
        ]
    )

    # ── 4. AEB Node ───────────────────────────────────────────────────────────
    aeb_node = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='aeb_acc',
                executable='aeb_node',
                name='aeb_node',
                output='screen',
                parameters=[{'use_sim_time': True}],
            )
        ]
    )

    # ── 5. ACC Node ───────────────────────────────────────────────────────────
    acc_node = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='aeb_acc',
                executable='acc_node',
                name='acc_node',
                output='screen',
                parameters=[{'use_sim_time': True}],
            )
        ]
    )

    # ── 6. Lead vehicle script ────────────────────────────────────────────────
    lead_node = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='aeb_acc',
                executable='lead_vehicle_script',
                name='lead_vehicle_script',
                output='screen',
            )
        ]
    )

    return LaunchDescription([
        gazebo,
        bridge_lka,
        bridge_aeb_acc,
        lka_node,
        aeb_node,
        acc_node,
        lead_node,
    ])
