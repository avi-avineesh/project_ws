import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    pkg_path   = get_package_share_directory('autonomous_car')
    urdf_file  = os.path.join(pkg_path, 'urdf',   'autonomous_car.urdf')
    world_file = os.path.join(pkg_path, 'worlds', 'aeb_world.sdf')
    meshes_abs = os.path.join(pkg_path, 'meshes')  # absolute path to meshes

    # Read URDF and replace package:// URIs with absolute paths
    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    # Gazebo does NOT understand package:// — replace with absolute file:// path
    robot_description = robot_description.replace(
        'package://autonomous_car/meshes/',
        f'file://{meshes_abs}/'
    )

    # Write resolved URDF to /tmp for Gazebo to load directly
    tmp_urdf = '/tmp/autonomous_car_resolved.urdf'
    with open(tmp_urdf, 'w') as f:
        f.write(robot_description)

    return LaunchDescription([

        # 1. Gazebo with world
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', world_file],
            output='screen',
        ),

        # 2. Robot State Publisher (uses original package:// URDF — fine for RViz/TF)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': True,
            }],
            output='screen',
        ),

        # 3. Spawn using the resolved URDF (absolute mesh paths)
        TimerAction(
            period=5.0,
            actions=[
                ExecuteProcess(
                    cmd=[
                        'gz', 'service',
                        '-s', '/world/aeb_world/create',
                        '--reqtype', 'gz.msgs.EntityFactory',
                        '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '5000',
                        '--req',
                        f'sdf_filename: "{tmp_urdf}", name: "autonomous_car", '
                        f'pose: {{position: {{x: 0.3, y: 0.0, z: 0.08}}}}',
                    ],
                    output='screen',
                ),
            ],
        ),

        # 4. Bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/gz/lidar_range@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/gz/tof_left@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/gz/tof_right@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            ],
            output='screen',
        ),
    ])
