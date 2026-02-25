#!/usr/bin/env python3
"""
Spawn car with namespace substitution.
Replaces topic names in URDF so two cars can run independently.
"""
import subprocess, os, rclpy
from rclpy.node import Node


def make_namespaced_urdf(urdf_path, ns, meshes_abs):
    with open(urdf_path, 'r') as f:
        urdf = f.read()
    # Resolve mesh paths
    urdf = urdf.replace('package://autonomous_car/meshes/', f'file://{meshes_abs}/')
    # Namespace all topics
    urdf = urdf.replace('<topic>cmd_vel</topic>',
                        f'<topic>{ns}/cmd_vel</topic>')
    urdf = urdf.replace('<odom_topic>odom</odom_topic>',
                        f'<odom_topic>{ns}/odom</odom_topic>')
    urdf = urdf.replace('<tf_topic>tf</tf_topic>',
                        f'<tf_topic>{ns}/tf</tf_topic>')
    urdf = urdf.replace('<topic>/gz/lidar_range</topic>',
                        f'<topic>/{ns}/lidar_range</topic>')
    urdf = urdf.replace('<topic>/gz/tof_left</topic>',
                        f'<topic>/{ns}/tof_left</topic>')
    urdf = urdf.replace('<topic>/gz/tof_right</topic>',
                        f'<topic>/{ns}/tof_right</topic>')
    return urdf


class SpawnCarNS(Node):

    def __init__(self):
        super().__init__('spawn_car_ns')
        self.declare_parameter('ns',  'ego_aeb')
        self.declare_parameter('x',   0.3)
        self.declare_parameter('y',  -1.25)
        self.declare_parameter('z',   0.15)

        ns = self.get_parameter('ns').value
        x  = self.get_parameter('x').value
        y  = self.get_parameter('y').value
        z  = self.get_parameter('z').value

        from ament_index_python.packages import get_package_share_directory
        pkg        = get_package_share_directory('autonomous_car')
        urdf_file  = os.path.join(pkg, 'urdf', 'autonomous_car.urdf')
        meshes_abs = os.path.join(pkg, 'meshes')

        urdf = make_namespaced_urdf(urdf_file, ns, meshes_abs)

        tmp = f'/tmp/{ns}_resolved.urdf'
        with open(tmp, 'w') as f:
            f.write(urdf)

        req = (f'sdf_filename: "{tmp}", name: "{ns}", '
               f'pose: {{position: {{x: {x}, y: {y}, z: {z}}}}}')

        self.get_logger().info(f'Spawning {ns} at ({x},{y},{z})')
        result = subprocess.run([
            'gz', 'service', '-s', '/world/aeb_world/create',
            '--reqtype', 'gz.msgs.EntityFactory',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000', '--req', req
        ], capture_output=True, text=True)

        if 'true' in result.stdout:
            self.get_logger().info(f'{ns} spawned ✓')
        else:
            self.get_logger().error(f'Spawn failed: {result.stderr}')

        raise SystemExit


def main(args=None):
    rclpy.init(args=args)
    try:
        SpawnCarNS()
    except SystemExit:
        pass
    rclpy.shutdown()

if __name__ == '__main__':
    main()
