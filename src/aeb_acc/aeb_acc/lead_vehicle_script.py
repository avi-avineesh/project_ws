#!/usr/bin/env python3
"""
Lead Vehicle Script v7
=======================
- Starts at 0.4 m/s when /start_acc received (ego runs at 1.0 m/s → catches up)
- Stops at absolute x=9.5m (road end)
- Ego ACC algo then applies partial → hard → full brake
- /stop_demo resets for next run
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class LeadVehicleScript(Node):

    def __init__(self):
        super().__init__('lead_vehicle_script')

        self._started     = False
        self._stopped     = False
        self._lead_speed  = 0.4          # slower than ego (1.0) so ego catches up
        self._spawn_x     = 4.3          # where lead vehicle is placed in world
        self._odom_x      = 0.0          # relative odom from spawn
        self._stop_abs_x  = 9.5          # absolute x to stop (road ends at 10m)

        self.pub = self.create_publisher(Twist, '/lead_vehicle/cmd_vel', 10)

        self.create_subscription(String,   '/start_acc',         self._start_cb, 10)
        self.create_subscription(String,   '/stop_demo',         self._stop_cb,  10)
        self.create_subscription(Odometry, '/lead_vehicle/odom', self._odom_cb,  10)

        self.create_timer(0.05, self._loop)

        self.get_logger().info(
            f'Lead vehicle ready — will move at {self._lead_speed} m/s '
            f'on /start_acc, stops at x={self._stop_abs_x}m')

    def _start_cb(self, msg):
        if msg.data.lower() == 'start' and not self._started:
            self._started   = True
            self._stopped   = False
            self._odom_x    = 0.0
            self.get_logger().warn(
                f'Lead vehicle MOVING at {self._lead_speed} m/s')

    def _stop_cb(self, msg):
        if msg.data.lower() == 'stop':
            self._started  = False
            self._stopped  = False
            self._odom_x   = 0.0
            self.get_logger().warn('Lead vehicle RESET — ready for next demo')

    def _odom_cb(self, msg):
        self._odom_x = msg.pose.pose.position.x

    @property
    def _abs_x(self):
        return self._spawn_x + self._odom_x

    def _loop(self):
        cmd = Twist()

        if not self._started:
            cmd.linear.x = 0.0

        elif not self._stopped and self._abs_x >= self._stop_abs_x:
            self._stopped    = True
            cmd.linear.x     = 0.0
            self.get_logger().warn(
                f'Lead vehicle STOPPED at x={self._abs_x:.2f}m — '
                f'ego should now brake!')

        elif self._stopped:
            cmd.linear.x = 0.0      # hold stopped firmly

        else:
            cmd.linear.x = self._lead_speed

        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(LeadVehicleScript())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
