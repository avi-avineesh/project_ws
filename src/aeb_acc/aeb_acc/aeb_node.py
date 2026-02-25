#!/usr/bin/env python3
"""
AEB Node — ego_aeb car only
Topics: /ego_aeb/lidar_range, /ego_aeb/tof_left, /ego_aeb/tof_right
Publishes: /ego_aeb/cmd_vel, /aeb_status
Trigger: /start_aeb  Reset: /stop_demo
"""
import rclpy, math
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class AEBNode(Node):

    def __init__(self):
        super().__init__('aeb_node')

        self.declare_parameter('max_speed',     1.0)
        self.declare_parameter('warn_dist',     2.00)
        self.declare_parameter('partial_dist',  1.00)
        self.declare_parameter('hard_dist',     0.40)
        self.declare_parameter('stop_dist',     0.05)

        self.max_speed    = self.get_parameter('max_speed').value
        self.warn_dist    = self.get_parameter('warn_dist').value
        self.partial_dist = self.get_parameter('partial_dist').value
        self.hard_dist    = self.get_parameter('hard_dist').value
        self.stop_dist    = self.get_parameter('stop_dist').value

        self.lidar  = float('inf')
        self.tof_l  = float('inf')
        self.tof_r  = float('inf')
        self.speed  = 0.0
        self.state  = 'IDLE'
        self.started = False
        self.stopped = False

        self.create_subscription(LaserScan, '/ego_aeb/lidar_range', self._lidar,  10)
        self.create_subscription(LaserScan, '/ego_aeb/tof_left',    self._tof_l,  10)
        self.create_subscription(LaserScan, '/ego_aeb/tof_right',   self._tof_r,  10)
        self.create_subscription(Odometry,  '/ego_aeb/odom',        self._odom,   10)
        self.create_subscription(String,    '/start_aeb',           self._start,  10)
        self.create_subscription(String,    '/stop_demo',           self._stop,   10)
        self.create_subscription(String,    '/manual_override',     self._manual, 10)

        self.cmd_pub    = self.create_publisher(Twist,  '/ego_aeb/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/aeb_status',      10)

        self._manual_active = False
        self.create_timer(0.02, self._loop)
        self.get_logger().info('AEB node ready — waiting for /start_aeb')

    def _lidar(self, msg):
        r = [x for x in msg.ranges if math.isfinite(x) and msg.range_min < x < msg.range_max]
        self.lidar = min(r) if r else float('inf')

    def _tof_l(self, msg):
        r = [x for x in msg.ranges if math.isfinite(x) and msg.range_min < x < msg.range_max]
        self.tof_l = min(r) if r else float('inf')

    def _tof_r(self, msg):
        r = [x for x in msg.ranges if math.isfinite(x) and msg.range_min < x < msg.range_max]
        self.tof_r = min(r) if r else float('inf')

    def _odom(self, msg):
        self.speed = msg.twist.twist.linear.x

    def _start(self, msg):
        if msg.data.lower() == 'start' and not self._manual_active:
            self.started = True
            self.stopped = False
            self.get_logger().warn('AEB START')

    def _stop(self, msg):
        if msg.data.lower() == 'stop':
            self.started = False
            self.stopped = False
            self.get_logger().warn('AEB RESET')

    def _manual(self, msg):
        self._manual_active = (msg.data.lower() == 'on')
        if self._manual_active:
            self.started = False

    def _dist(self):
        return min(self.lidar, self.tof_l, self.tof_r)

    def _loop(self):
        if self._manual_active:
            return   # manual mode — GUI publishes directly

        cmd = Twist()
        dist = self._dist()

        if not self.started or self.stopped:
            self.state = 'IDLE' if not self.stopped else 'AEB_STOP'
            cmd.linear.x = 0.0
        elif dist <= self.stop_dist:
            self.stopped = True
            self.state = 'AEB_STOP'; cmd.linear.x = 0.0
        elif dist <= self.hard_dist:
            self.state = 'AEB_HARD_BRAKE'; cmd.linear.x = self.max_speed * 0.05
        elif dist <= self.partial_dist:
            self.state = 'AEB_PARTIAL_BRAKE'; cmd.linear.x = self.max_speed * 0.25
        elif dist <= self.warn_dist:
            self.state = 'AEB_WARNING'; cmd.linear.x = self.max_speed
        else:
            self.state = 'CLEAR'; cmd.linear.x = self.max_speed

        self.cmd_pub.publish(cmd)

        status = String()
        status.data = f'{self.state}|{dist:.3f}|{cmd.linear.x:.3f}|{self.speed:.3f}'
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(AEBNode())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
