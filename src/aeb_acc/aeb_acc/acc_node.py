#!/usr/bin/env python3
"""
ACC Node v2
===========
Fixed braking profile:
  > 2.0m   ACC_CATCH_UP   full speed
  2.0m     ACC_APPROACH   proportional ramp
  0.6m     ACC_FOLLOW     PID gap control
  0.35m    AEB_PARTIAL    25% speed  ← clear step down
  0.15m    AEB_HARD       5% speed   ← near stop
  0.05m    ACC_STOP       0 m/s      ← full stop
"""
import rclpy, math
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class ACCNode(Node):

    def __init__(self):
        super().__init__('acc_node')

        self.declare_parameter('max_speed',   1.0)
        self.declare_parameter('acc_gap',     0.50)
        self.declare_parameter('warn_dist',   2.00)
        self.declare_parameter('partial_dist',0.35)
        self.declare_parameter('hard_dist',   0.15)
        self.declare_parameter('stop_dist',   0.05)

        self.max_speed   = self.get_parameter('max_speed').value
        self.acc_gap     = self.get_parameter('acc_gap').value
        self.warn_dist   = self.get_parameter('warn_dist').value
        self.partial_dist= self.get_parameter('partial_dist').value
        self.hard_dist   = self.get_parameter('hard_dist').value
        self.stop_dist   = self.get_parameter('stop_dist').value

        self.lidar   = float('inf')
        self.speed   = 0.0
        self.state   = 'IDLE'
        self.started = False
        self.stopped = False
        self._manual_active = False

        # PID
        self.kp = 1.5; self.ki = 0.05; self.kd = 0.4
        self._integral = 0.0; self._prev_err = 0.0
        self._last_t = self.get_clock().now()

        self.create_subscription(LaserScan, '/ego_acc/lidar_range', self._lidar,  10)
        self.create_subscription(Odometry,  '/ego_acc/odom',        self._odom,   10)
        self.create_subscription(String,    '/start_acc',           self._start,  10)
        self.create_subscription(String,    '/stop_demo',           self._stop,   10)
        self.create_subscription(String,    '/manual_override',     self._manual, 10)

        self.cmd_pub    = self.create_publisher(Twist,  '/ego_acc/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/acc_status',      10)

        self.create_timer(0.02, self._loop)
        self.get_logger().info('ACC node ready')

    def _lidar(self, msg):
        r = [x for x in msg.ranges if math.isfinite(x) and msg.range_min < x < msg.range_max]
        self.lidar = min(r) if r else float('inf')

    def _odom(self, msg):
        self.speed = msg.twist.twist.linear.x

    def _start(self, msg):
        if msg.data.lower() == 'start' and not self._manual_active:
            self.started = True
            self.stopped = False
            self._integral = 0.0; self._prev_err = 0.0
            self.get_logger().warn('ACC START')

    def _stop(self, msg):
        if msg.data.lower() == 'stop':
            self.started = False
            self.stopped = False
            self.get_logger().warn('ACC RESET')

    def _manual(self, msg):
        self._manual_active = (msg.data.lower() == 'on')
        if self._manual_active:
            self.started = False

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

    def _loop(self):
        if self._manual_active:
            return

        cmd  = Twist()
        dist = self.lidar

        if not self.started or self.stopped:
            state = 'IDLE' if not self.stopped else 'ACC_STOP'
            cmd.linear.x = 0.0
        # ── AEB emergency zone (lead vehicle stopped) ────────────────────
        elif dist <= self.stop_dist:
            self.stopped = True
            state = 'ACC_STOP'
            cmd.linear.x = 0.0
        elif dist <= self.hard_dist:
            state = 'AEB_HARD_BRAKE'
            cmd.linear.x = self.max_speed * 0.05    # 5% — almost stopped
        elif dist <= self.partial_dist:
            state = 'AEB_PARTIAL_BRAKE'
            cmd.linear.x = self.max_speed * 0.25    # 25% — clear step down
        # ── ACC zone (lead vehicle moving) ───────────────────────────────
        elif dist <= self.acc_gap + 0.15:
            state = 'ACC_FOLLOW'
            cmd.linear.x = self._pid(dist)           # PID gap hold
        elif dist <= self.warn_dist:
            t = (dist - self.acc_gap) / (self.warn_dist - self.acc_gap)
            state = 'ACC_APPROACH'
            cmd.linear.x = self.max_speed * max(0.3, t)
        else:
            state = 'ACC_CATCH_UP'
            cmd.linear.x = self.max_speed

        if not self.started:
            state = 'IDLE'

        if state != self.state:
            self.get_logger().warn(
                f'ACC {self.state} → {state}  dist={dist:.3f}m  '
                f'cmd={cmd.linear.x:.3f}m/s')
            self.state = state

        self.cmd_pub.publish(cmd)

        s = String()
        s.data = f'{self.state}|{dist:.3f}|{cmd.linear.x:.3f}|{self.speed:.3f}'
        self.status_pub.publish(s)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(ACCNode())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
