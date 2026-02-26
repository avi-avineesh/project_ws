#!/usr/bin/env python3
"""
spawn_car_ns.py  —  Spawn car with namespace + optional camera injection
=========================================================================
Parameters:
  ns     : namespace string   (default: 'ego_aeb')
  x      : spawn X            (default: 0.3)
  y      : spawn Y            (default: -1.25)
  z      : spawn Z            (default: 0.15)
  yaw    : heading in radians (default: 0.0)
  world  : Gazebo world name  (default: 'lka_world')

If ns == 'lka_car':
  - Strips ALL camera blocks from URDF (avoids duplicate-link errors)
  - Re-injects a clean camera link tilted 25° down, 14cm forward
  - Camera topic: /lka_car/camera/image_raw
"""
import re
import subprocess
import os
import rclpy
from rclpy.node import Node


# ── Camera URDF to inject for lka_car ─────────────────────────────────────────
CAMERA_LINK_TEMPLATE = """
  <link name="{ns}_camera_link">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="0.01"/>
      <inertia ixx="1e-6" ixy="0" ixz="0" iyy="1e-6" iyz="0" izz="1e-6"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><box size="0.02 0.05 0.02"/></geometry>
      <material name="black"><color rgba="0.1 0.1 0.1 1"/></material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><box size="0.02 0.05 0.02"/></geometry>
    </collision>
  </link>
  <joint name="{ns}_camera_joint" type="fixed">
    <origin xyz="0.14 0 0.08" rpy="0 0.436 0"/>
    <parent link="base_link"/>
    <child  link="{ns}_camera_link"/>
  </joint>
  <gazebo reference="{ns}_camera_link">
    <sensor name="{ns}_camera" type="camera">
      <pose>0 0 0 0 0 0</pose>
      <always_on>true</always_on>
      <visualize>true</visualize>
      <update_rate>30</update_rate>
      <camera name="{ns}_front_camera">
        <horizontal_fov>1.3962634</horizontal_fov>
        <image>
          <width>640</width>
          <height>480</height>
          <format>R8G8B8</format>
        </image>
        <clip><near>0.02</near><far>15.0</far></clip>
        <noise><type>gaussian</type><mean>0.0</mean><stddev>0.007</stddev></noise>
      </camera>
      <topic>/{ns}/camera/image_raw</topic>
    </sensor>
  </gazebo>
"""


def strip_camera_from_urdf(urdf: str) -> str:
    """Remove all camera link/joint/gazebo blocks added by SolidWorks or previous injections."""
    # Remove <link name="camera_link">...</link>
    urdf = re.sub(
        r'<link\s+name="[^"]*camera[^"]*">.*?</link>',
        '', urdf, flags=re.DOTALL | re.IGNORECASE
    )
    # Remove <joint name="cameralink" ...>...</joint>
    urdf = re.sub(
        r'<joint\s+name="[^"]*camera[^"]*"[^>]*>.*?</joint>',
        '', urdf, flags=re.DOTALL | re.IGNORECASE
    )
    # Remove <gazebo reference="camera_link">...</gazebo>
    urdf = re.sub(
        r'<gazebo\s+reference="[^"]*camera[^"]*">.*?</gazebo>',
        '', urdf, flags=re.DOTALL | re.IGNORECASE
    )
    return urdf


def make_namespaced_urdf(urdf_path: str, ns: str, meshes_abs: str) -> str:
    with open(urdf_path, 'r') as f:
        urdf = f.read()

    # 1. Resolve mesh paths
    urdf = urdf.replace(
        'package://autonomous_car/meshes/',
        f'file://{meshes_abs}/'
    )

    # 2. Strip ALL camera blocks (prevents duplicate-link crash)
    urdf = strip_camera_from_urdf(urdf)

    # 3. Namespace all sensor/drive topics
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

    # 4. Inject camera ONLY for lka_car
    if ns == 'lka_car':
        camera_urdf = CAMERA_LINK_TEMPLATE.format(ns=ns)
        # Insert before closing </robot> tag
        urdf = urdf.replace('</robot>', camera_urdf + '\n</robot>')

    return urdf


class SpawnCarNS(Node):

    def __init__(self):
        super().__init__('spawn_car_ns')

        self.declare_parameter('ns',    'ego_aeb')
        self.declare_parameter('x',     0.3)
        self.declare_parameter('y',    -1.25)
        self.declare_parameter('z',     0.15)
        self.declare_parameter('yaw',   0.0)
        self.declare_parameter('world', 'lka_world')

        ns    = self.get_parameter('ns').value
        x     = self.get_parameter('x').value
        y     = self.get_parameter('y').value
        z     = self.get_parameter('z').value
        yaw   = self.get_parameter('yaw').value
        world = self.get_parameter('world').value

        from ament_index_python.packages import get_package_share_directory
        pkg        = get_package_share_directory('autonomous_car')
        urdf_file  = os.path.join(pkg, 'urdf', 'autonomous_car.urdf')
        meshes_abs = os.path.join(pkg, 'meshes')

        urdf = make_namespaced_urdf(urdf_file, ns, meshes_abs)

        tmp = f'/tmp/{ns}_resolved.urdf'
        with open(tmp, 'w') as f:
            f.write(urdf)

        # Build pose string with yaw (orientation as quaternion z/w)
        import math
        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)

        req = (
            f'sdf_filename: "{tmp}", '
            f'name: "{ns}", '
            f'pose: {{'
            f'position: {{x: {x}, y: {y}, z: {z}}}, '
            f'orientation: {{x: 0, y: 0, z: {qz:.6f}, w: {qw:.6f}}}'
            f'}}'
        )

        self.get_logger().info(f'Spawning [{ns}] at ({x},{y},{z}) yaw={math.degrees(yaw):.1f}° in world [{world}]')

        result = subprocess.run([
            'gz', 'service',
            '-s', f'/world/{world}/create',
            '--reqtype', 'gz.msgs.EntityFactory',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000',
            '--req', req
        ], capture_output=True, text=True)

        if 'true' in result.stdout:
            self.get_logger().info(f'✓ {ns} spawned successfully')
        else:
            self.get_logger().error(f'Spawn failed!\nstdout: {result.stdout}\nstderr: {result.stderr}')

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
