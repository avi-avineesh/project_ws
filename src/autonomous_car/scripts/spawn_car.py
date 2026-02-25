#!/usr/bin/env python3
"""
Spawn Car Node
Reads 'mode' parameter and spawns ego car on correct track:
  aeb → Y = -1.25m  (AEB track)
  acc → Y = +1.25m  (ACC track)
"""
import subprocess, os, rclpy
from rclpy.node import Node


class SpawnCar(Node):

    def __init__(self):
        super().__init__('spawn_car')
        self.declare_parameter('mode', 'aeb')
        mode = self.get_parameter('mode').value

        y = -1.25 if mode == 'aeb' else 1.25

        tmp_urdf = '/tmp/autonomous_car_resolved.urdf'
        req = (
            f'sdf_filename: "{tmp_urdf}", '
            f'name: "autonomous_car", '
            f'pose: {{position: {{x: 0.3, y: {y}, z: 0.15}}}}'
        )

        self.get_logger().info(f'Spawning car on {mode.upper()} track at Y={y}')

        result = subprocess.run([
            'gz', 'service',
            '-s', '/world/aeb_world/create',
            '--reqtype', 'gz.msgs.EntityFactory',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000',
            '--req', req
        ], capture_output=True, text=True)

        if 'true' in result.stdout:
            self.get_logger().info(f'Car spawned on {mode.upper()} track ✓')
        else:
            self.get_logger().error(f'Spawn failed: {result.stdout} {result.stderr}')

        # Shutdown after spawning
        raise SystemExit


def main(args=None):
    rclpy.init(args=args)
    try:
        SpawnCar()
    except SystemExit:
        pass
    rclpy.shutdown()

if __name__ == '__main__':
    main()
