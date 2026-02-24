#!/usr/bin/env python3
"""
ackermann_steering.py
=====================
ROS 2 Jazzy — rclpy node

Converts /cmd_vel → individual joint commands using Ackermann geometry.

Subscribes:
  /cmd_vel  (geometry_msgs/Twist)
    linear.x  : wheel speed [rad/s]  (+forward, -reverse)
    angular.z : virtual centre-wheel steering angle [rad]  (+left, -right)

Publishes:
  /left_steering_controller/commands   (std_msgs/Float64MultiArray)
  /right_steering_controller/commands  (std_msgs/Float64MultiArray)
  /drive_wheel_controller/commands     (std_msgs/Float64MultiArray)
    → order: [leftrear, rightrear, leftfront, rightfront]

Ackermann geometry from URDF joint origins:
  Wheelbase  L = 0.30 m  (front x=0.16889, rear x=-0.13111)
  Track      W = 0.231 m (knuckle pivots at y=±0.1155)
  Max steer  δ = ±0.52 rad (~30°)

Sign convention (both knuckle z-axes point up = CCW = left):
  δ > 0  → turning LEFT   (left inner, right outer)
  δ < 0  → turning RIGHT  (right inner, left outer)
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


# ── Vehicle geometry ──────────────────────────────────────────────────────────
WHEELBASE   = 0.30    # m
TRACK_WIDTH = 0.231   # m
MAX_STEER   = 0.52    # rad  (~30°)


def ackermann_angles(delta: float) -> tuple[float, float]:
    """
    Compute left and right knuckle angles for virtual centre-wheel
    steering angle `delta`.

    Returns (left_angle, right_angle) in radians.

    When delta > 0 (left turn):
      left  = inner wheel → larger magnitude
      right = outer wheel → smaller magnitude
    """
    if abs(delta) < 1e-6:
        return 0.0, 0.0

    # Turning radius to rear-axle midpoint (signed)
    R = WHEELBASE / math.tan(delta)
    half_w = TRACK_WIDTH / 2.0
    sign   = math.copysign(1.0, delta)

    left_angle  = sign * abs(math.atan2(WHEELBASE, abs(R) - half_w))
    right_angle = sign * abs(math.atan2(WHEELBASE, abs(R) + half_w))

    # Clamp to joint limits
    left_angle  = max(-MAX_STEER, min(MAX_STEER, left_angle))
    right_angle = max(-MAX_STEER, min(MAX_STEER, right_angle))

    return left_angle, right_angle


class AckermannSteeringNode(Node):

    def __init__(self):
        super().__init__('ackermann_steering')

        # ── Publishers ────────────────────────────────────────────
        self.pub_left_steer = self.create_publisher(
            Float64MultiArray,
            '/left_steering_controller/commands',
            10,
        )
        self.pub_right_steer = self.create_publisher(
            Float64MultiArray,
            '/right_steering_controller/commands',
            10,
        )
        self.pub_drive = self.create_publisher(
            Float64MultiArray,
            '/drive_wheel_controller/commands',
            10,
        )

        # ── Subscriber ────────────────────────────────────────────
        self.create_subscription(
            Twist,
            '/cmd_vel',
            self._cmd_vel_callback,
            10,
        )

        self.get_logger().info('=' * 55)
        self.get_logger().info('  Ackermann Steering Node  —  autonomous_car')
        self.get_logger().info('=' * 55)
        self.get_logger().info(f'  Wheelbase   L = {WHEELBASE:.3f} m')
        self.get_logger().info(f'  Track width W = {TRACK_WIDTH:.3f} m')
        self.get_logger().info(f'  Max steer   δ = ±{MAX_STEER:.3f} rad (±{math.degrees(MAX_STEER):.1f}°)')
        self.get_logger().info('  Listening on /cmd_vel')
        self.get_logger().info('    linear.x  = wheel speed  [rad/s]')
        self.get_logger().info('    angular.z = steering angle [rad, +left]')
        self.get_logger().info('=' * 55)

    def _cmd_vel_callback(self, msg: Twist):
        speed = msg.linear.x
        delta = msg.angular.z

        # Clamp input steering
        delta = max(-MAX_STEER, min(MAX_STEER, delta))

        # Ackermann geometry
        left_angle, right_angle = ackermann_angles(delta)

        # ── Steering commands ─────────────────────────────────────
        left_msg        = Float64MultiArray()
        left_msg.data   = [left_angle]
        right_msg       = Float64MultiArray()
        right_msg.data  = [right_angle]

        self.pub_left_steer.publish(left_msg)
        self.pub_right_steer.publish(right_msg)

        # ── Drive wheel commands  [leftrear, rightrear, leftfront, rightfront] ──
        drive_msg      = Float64MultiArray()
        drive_msg.data = [speed, speed, speed, speed]
        self.pub_drive.publish(drive_msg)

        self.get_logger().debug(
            f'cmd_vel → speed={speed:.3f} rad/s  delta={delta:.3f} rad  '
            f'l_steer={left_angle:.3f}  r_steer={right_angle:.3f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = AckermannSteeringNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
