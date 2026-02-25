#!/usr/bin/env python3
"""
AEB + ACC Node v5
=================
- Subscribes /start  → begin scenario
- Subscribes /stop_demo → full reset (can re-start)
- Publishes /aeb_state for GUI
"""
import rclpy, math
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class AEBACCNode(Node):

    def __init__(self):
        super().__init__('aeb_acc_node')

        self.declare_parameter('mode',          'aeb')
        self.declare_parameter('max_speed',     1.0)
        self.declare_parameter('acc_gap',       0.50)
        self.declare_parameter('warn_dist',     2.00)
        self.declare_parameter('partial2_dist', 1.00)
        self.declare_parameter('hard_dist',     0.40)
        self.declare_parameter('stop_dist',     0.05)

        self.mode          = self.get_parameter('mode').value
        self.max_speed     = self.get_parameter('max_speed').value
        self.acc_gap       = self.get_parameter('acc_gap').value
        self.warn_dist     = self.get_parameter('warn_dist').value
        self.partial2_dist = self.get_parameter('partial2_dist').value
        self.hard_dist     = self.get_parameter('hard_dist').value
        self.stop_dist     = self.get_parameter('stop_dist').value

        self.lidar_dist    = float('inf')
        self.tof_left      = float('inf')
        self.tof_right     = float('inf')
        self.current_speed = 0.0
        self.prev_state    = 'IDLE'
        self.started       = False
        self.stopped       = False

        self.kp = 1.2; self.ki = 0.05; self.kd = 0.3
        self._integral = 0.0; self._prev_err = 0.0
        self._last_t = self.get_clock().now()

        self.create_subscription(LaserScan, '/gz/lidar_range', self._lidar_cb,  10)
        self.create_subscription(LaserScan, '/gz/tof_left',    self._tof_l_cb,  10)
        self.create_subscription(LaserScan, '/gz/tof_right',   self._tof_r_cb,  10)
        self.create_subscription(Odometry,  '/odom',           self._odom_cb,   10)
        self.create_subscription(String,    '/start',          self._start_cb,  10)
        self.create_subscription(String,    '/stop_demo',      self._stop_cb,   10)

        self.cmd_pub   = self.create_publisher(Twist,  '/cmd_vel',   10)
        self.state_pub = self.create_publisher(String, '/aeb_state', 10)

        self.create_timer(0.02, self._loop)

        self.get_logger().info('=' * 56)
        self.get_logger().info(f'  AEB+ACC  MODE={self.mode.upper()}')
        self.get_logger().info('  Waiting for GUI start button...')
        self.get_logger().info('=' * 56)

    def _lidar_cb(self, msg):
        r = [x for x in msg.ranges if math.isfinite(x) and msg.range_min < x < msg.range_max]
        self.lidar_dist = min(r) if r else float('inf')

    def _tof_l_cb(self, msg):
        r = [x for x in msg.ranges if math.isfinite(x) and msg.range_min < x < msg.range_max]
        self.tof_left = min(r) if r else float('inf')

    def _tof_r_cb(self, msg):
        r = [x for x in msg.ranges if math.isfinite(x) and msg.range_min < x < msg.range_max]
        self.tof_right = min(r) if r else float('inf')

    def _odom_cb(self, msg):
        self.current_speed = msg.twist.twist.linear.x

    def _start_cb(self, msg):
        if msg.data.lower() == 'start' and not self.started:
            self.started = True
            self.stopped = False
            self._integral = 0.0
            self._prev_err = 0.0
            self.get_logger().warn(f'[{self.mode.upper()}] START — scenario running!')

    def _stop_cb(self, msg):
        if msg.data.lower() == 'stop':
            self.started = False
            self.stopped = False
            self.prev_state = 'IDLE'
            self.get_logger().warn(f'[{self.mode.upper()}] RESET — ready for next demo')

    def _dist(self):
        if self.mode == 'acc':
            return self.lidar_dist
        return min(self.lidar_dist, self.tof_left, self.tof_right)

    def _pid(self, dist):
        now = self.get_clock().now()
        dt  = max((now - self._last_t).nanoseconds * 1e-9, 0.001)
        self._last_t = now
        err = dist - self.acc_gap
        self._integral = max(-1.0, min(1.0, self._integral + err * dt))
        deriv = (err - self._prev_err) / dt
        self._prev_err = err
        return max(0.0, min(self.max_speed,
                            self.kp * err + self.ki * self._integral + self.kd * deriv))

    def _publish_state(self, state, dist, speed):
        msg = String()
        msg.data = f'{state}|{dist:.3f}|{speed:.3f}|{self.current_speed:.3f}|{self.mode}'
        self.state_pub.publish(msg)
        if state != self.prev_state:
            self.get_logger().warn(
                f'[{self.mode.upper()}] {self.prev_state} → {state}  '
                f'dist={dist:.3f}m  cmd={speed:.3f}m/s')
            self.prev_state = state

    def _loop(self):
        cmd   = Twist()
        dist  = self._dist()
        speed = 0.0
        state = 'IDLE'

        if not self.started:
            state = 'IDLE'; speed = 0.0
        elif self.stopped:
            state = 'STOP'; speed = 0.0
        elif self.mode == 'aeb':
            speed, state = self._aeb(dist)
        else:
            speed, state = self._acc(dist)

        self._publish_state(state, dist, speed)
        cmd.linear.x = speed
        self.cmd_pub.publish(cmd)

    def _aeb(self, dist):
        if dist <= self.stop_dist:
            self.stopped = True
            return 0.0,                          'AEB_STOP'
        if dist <= self.hard_dist:
            return self.max_speed * 0.05,        'AEB_HARD_BRAKE'
        if dist <= self.partial2_dist:
            return self.max_speed * 0.25,        'AEB_PARTIAL_BRAKE'
        if dist <= self.warn_dist:
            return self.max_speed,               'AEB_WARNING'
        return self.max_speed,                   'CLEAR'

    def _acc(self, dist):
        if dist <= self.stop_dist:
            self.stopped = True
            return 0.0,                          'ACC_STOP'
        if dist <= 0.15:
            return self.max_speed * 0.05,        'AEB_HARD_BRAKE'
        if dist <= 0.25:
            return self.max_speed * 0.20,        'AEB_PARTIAL_BRAKE'
        if dist <= self.acc_gap + 0.10:
            return self._pid(dist),              'ACC_FOLLOW'
        if dist <= self.warn_dist:
            t = (dist - self.acc_gap) / (self.warn_dist - self.acc_gap)
            return self.max_speed * max(0.3, t), 'ACC_APPROACH'
        return self.max_speed,                   'ACC_CATCH_UP'


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(AEBACCNode())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
