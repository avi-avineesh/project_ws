#!/usr/bin/env python3
"""
aeb_node.py  —  Autonomous Emergency Braking
=============================================
ROS 2 Jazzy  |  Package: autonomous_car

Architecture
------------
User sends drive commands to /cmd_vel_input.
This node:
  1. Reads TF-Luna LiDAR distance  (/gz/lidar_range)
  2. Reads ToF Left/Right distances (/gz/tof_left, /gz/tof_right)
  3. Passes the command through unchanged when the road is clear.
  4. Scales speed down gradually as obstacle approaches.
  5. Publishes ZERO velocity to /cmd_vel when the obstacle is too close.
  6. Resumes normal operation once the obstacle is gone.

Topics
------
Subscribes:
  /cmd_vel_input          geometry_msgs/Twist   — your drive command
  /gz/lidar_range         sensor_msgs/LaserScan — TF-Luna (0.2–8 m)
  /gz/tof_left            sensor_msgs/LaserScan — VL53L0X left  (0.03–2 m)
  /gz/tof_right           sensor_msgs/LaserScan — VL53L0X right (0.03–2 m)

Publishes:
  /cmd_vel                geometry_msgs/Twist   — safe command → Gazebo

Parameters (set in launch or via ros2 param set)
----------
  warn_distance   : 2.0   m  — start logging warning
  brake_distance  : 1.5   m  — begin proportional speed reduction
  stop_distance   : 0.40  m  — full stop (hard stop)
  use_sim_time    : true

AEB States
----------
  CLEAR   → full speed passthrough
  WARNING → speed scaled proportionally between brake_distance and stop_distance
  BRAKING → proportional slow-down
  STOPPED → zero velocity published regardless of input

Safe distance is computed as min(lidar, tof_left, tof_right).
Only activates when linear.x > 0 (won't brake in reverse).
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


# ── AEB states ────────────────────────────────────────────────────────────────
STATE_CLEAR   = 'CLEAR'
STATE_WARNING = 'WARNING'
STATE_BRAKING = 'BRAKING'
STATE_STOPPED = 'STOPPED'


class AEBNode(Node):

    def __init__(self):
        super().__init__('aeb_node')

        # ── Parameters ────────────────────────────────────────────
        self.declare_parameter('warn_distance',  2.0)
        self.declare_parameter('brake_distance', 1.5)
        self.declare_parameter('stop_distance',  0.40)

        self.warn_dist  = self.get_parameter('warn_distance').value
        self.brake_dist = self.get_parameter('brake_distance').value
        self.stop_dist  = self.get_parameter('stop_distance').value

        # ── Internal state ────────────────────────────────────────
        self._lidar_range  = float('inf')
        self._tof_left     = float('inf')
        self._tof_right    = float('inf')
        self._last_cmd     = Twist()          # most recent user command
        self._aeb_state    = STATE_CLEAR
        self._prev_state   = STATE_CLEAR

        # ── Subscribers ───────────────────────────────────────────
        self.create_subscription(
            Twist, '/cmd_vel_input',
            self._cmd_vel_cb, 10)

        self.create_subscription(
            LaserScan, '/gz/lidar_range',
            self._lidar_cb, 10)

        self.create_subscription(
            LaserScan, '/gz/tof_left',
            self._tof_left_cb, 10)

        self.create_subscription(
            LaserScan, '/gz/tof_right',
            self._tof_right_cb, 10)

        # ── Publisher ─────────────────────────────────────────────
        self._pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)

        # ── Timer — evaluate AEB at 20 Hz ─────────────────────────
        self.create_timer(0.05, self._aeb_timer_cb)

        self.get_logger().info('=' * 60)
        self.get_logger().info('  AEB Node started — autonomous_car')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'  Warn  distance : {self.warn_dist:.2f} m')
        self.get_logger().info(f'  Brake distance : {self.brake_dist:.2f} m')
        self.get_logger().info(f'  Stop  distance : {self.stop_dist:.2f} m')
        self.get_logger().info('  Send drive commands to /cmd_vel_input')
        self.get_logger().info('=' * 60)

    # ── Sensor callbacks ──────────────────────────────────────────────────────

    def _lidar_cb(self, msg: LaserScan):
        """TF-Luna: single forward ray, range in msg.ranges[0]."""
        if msg.ranges:
            r = msg.ranges[0]
            self._lidar_range = r if math.isfinite(r) else float('inf')

    def _tof_left_cb(self, msg: LaserScan):
        if msg.ranges:
            r = msg.ranges[0]
            self._tof_left = r if math.isfinite(r) else float('inf')

    def _tof_right_cb(self, msg: LaserScan):
        if msg.ranges:
            r = msg.ranges[0]
            self._tof_right = r if math.isfinite(r) else float('inf')

    def _cmd_vel_cb(self, msg: Twist):
        """Store the latest user drive command."""
        self._last_cmd = msg

    # ── Main AEB evaluation loop ──────────────────────────────────────────────

    def _aeb_timer_cb(self):
        # Closest obstacle from all sensors
        distance = min(self._lidar_range, self._tof_left, self._tof_right)

        # Only apply AEB when moving forward
        moving_forward = self._last_cmd.linear.x > 0.0

        # ── Determine state ───────────────────────────────────────
        if not moving_forward or distance > self.warn_dist:
            self._aeb_state = STATE_CLEAR

        elif distance > self.brake_dist:
            self._aeb_state = STATE_WARNING

        elif distance > self.stop_dist:
            self._aeb_state = STATE_BRAKING

        else:
            self._aeb_state = STATE_STOPPED

        # ── Log state transitions ─────────────────────────────────
        if self._aeb_state != self._prev_state:
            self.get_logger().info(
                f'AEB: {self._prev_state} → {self._aeb_state}  '
                f'[distance={distance:.3f} m]'
            )
            self._prev_state = self._aeb_state

        # ── Compute safe command ──────────────────────────────────
        out = Twist()

        if self._aeb_state == STATE_CLEAR:
            # Full passthrough
            out = self._last_cmd

        elif self._aeb_state == STATE_WARNING:
            # Full speed — just log (already logged above on transition)
            out = self._last_cmd

        elif self._aeb_state == STATE_BRAKING:
            # Proportional speed reduction:
            # speed = 0 at stop_dist, full speed at brake_dist
            ratio = (distance - self.stop_dist) / (self.brake_dist - self.stop_dist)
            ratio = max(0.0, min(1.0, ratio))
            out.linear.x  = self._last_cmd.linear.x  * ratio
            out.linear.y  = self._last_cmd.linear.y  * ratio
            out.angular.z = self._last_cmd.angular.z  # keep steering
            self.get_logger().debug(
                f'AEB BRAKING: ratio={ratio:.2f}  '
                f'speed={out.linear.x:.3f}  dist={distance:.3f}'
            )

        elif self._aeb_state == STATE_STOPPED:
            # Hard stop — publish zero
            out.linear.x  = 0.0
            out.linear.y  = 0.0
            out.angular.z = 0.0

        self._pub_cmd.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = AEBNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
