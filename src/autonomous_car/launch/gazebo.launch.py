import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    pkg        = get_package_share_directory('autonomous_car')
    world_file = os.path.join(pkg, 'worlds', 'aeb_world.sdf')
    urdf_file  = os.path.join(pkg, 'urdf',   'autonomous_car.urdf')

    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    return LaunchDescription([

        # 1. Gazebo
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', world_file],
            output='screen',
            additional_env={'GZ_SIM_RESOURCE_PATH': os.path.dirname(pkg)}
        ),

        # 2. Robot State Publisher (for TF — generic, both cars share)
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
             output='screen'),

        # 3. Bridge — all namespaced topics
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            arguments=[
                # ego_aeb topics
                '/ego_aeb/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/ego_aeb/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/ego_aeb/lidar_range@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/ego_aeb/tof_left@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/ego_aeb/tof_right@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                # ego_acc topics
                '/ego_acc/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/ego_acc/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/ego_acc/lidar_range@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                # lead vehicle
                '/lead_vehicle/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/lead_vehicle/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                # common
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            ],
            output='screen',
        ),

        # 4. Spawn ego_aeb at AEB track (Y=-1.25) after 5s
        TimerAction(period=5.0, actions=[
            Node(package='autonomous_car', executable='spawn_car_ns.py',
                 name='spawn_ego_aeb', output='screen',
                 parameters=[{'ns': 'ego_aeb', 'x': 0.3, 'y': -1.25, 'z': 0.15}])
        ]),

        # 5. Spawn ego_acc at ACC track (Y=+1.25) after 6s
        TimerAction(period=6.0, actions=[
            Node(package='autonomous_car', executable='spawn_car_ns.py',
                 name='spawn_ego_acc', output='screen',
                 parameters=[{'ns': 'ego_acc', 'x': 0.3, 'y': 1.25, 'z': 0.15}])
        ]),

        # 6. AEB node after 8s
        TimerAction(period=8.0, actions=[
            Node(package='aeb_acc', executable='aeb_node', name='aeb_node',
                 output='screen',
                 parameters=[{'use_sim_time': True, 'max_speed': 1.0,
                               'warn_dist': 2.0, 'partial_dist': 1.0,
                               'hard_dist': 0.4, 'stop_dist': 0.05}])
        ]),

        # 7. ACC node after 8s
        TimerAction(period=8.0, actions=[
            Node(package='aeb_acc', executable='acc_node', name='acc_node',
                 output='screen',
                 parameters=[{'use_sim_time': True, 'max_speed': 1.0,
                               'acc_gap': 0.5, 'warn_dist': 2.0,
                               'hard_dist': 0.4, 'stop_dist': 0.05}])
        ]),

        # 8. Lead vehicle after 8s
        TimerAction(period=8.0, actions=[
            Node(package='aeb_acc', executable='lead_vehicle_script',
                 name='lead_vehicle_script', output='screen',
                 parameters=[{'use_sim_time': True}])
        ]),
    ])
