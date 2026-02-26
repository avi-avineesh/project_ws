#!/usr/bin/env python3
"""
lka_node.py  —  Lane Keep Assist  v3
======================================
Tuned for Gazebo camera feed (640×480, 25° down tilt):
  White markings ~240 brightness, black road ~30, brown dirt ~130

KEY FEATURE: Width-based line filtering
  Lane markings = thick (15-80px wide in image)
  Thin lines / cracks / artifacts = narrow (<10px)
  → We measure blob width per row and reject thin detections

Algorithm pipeline:
  1. BGR → Grayscale → Gaussian blur
  2. Binary threshold (>175 = white)
  3. Width filter: erode then dilate to kill thin lines
  4. ROI: bottom 58%
  5. Sliding window (N=10) → left/right centroids
  6. Lateral PID → angular.z (steer)
  7. Speed controller → linear.x (slower in curves)
  8. Debug image published on /lka_car/camera/debug

Topics:
  Sub: /lka_car/camera/image_raw  /lka_car/odom  /start_lka  /stop_demo
  Pub: /lka_car/cmd_vel  /lka/status  /lka_car/camera/debug
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

import cv2
import numpy as np

try:
    from cv_bridge import CvBridge
    _HAVE_BRIDGE = True
except ImportError:
    _HAVE_BRIDGE = False


# ═══════════════════════════════════════════════════════
# TUNABLE PARAMETERS — adjust these after first test run
# ═══════════════════════════════════════════════════════

# Image processing
THRESH_VAL   = 175    # white pixel threshold (lane ~240, dirt ~130, road ~30)
ROI_FRAC     = 0.58   # use bottom 58% of image
ERODE_ITER   = 2      # erosion iterations to kill thin lines (<~8px)
DILATE_ITER  = 3      # dilation iterations to restore thick lines

# Sliding window
N_WINDOWS    = 10     # horizontal bands
MARGIN       = 65     # px search radius each side of previous centroid
MINPIX       = 18     # min white pixels to accept a window detection

# Lateral PID
KP           = 0.009  # proportional  — increase if car drifts too much
KI           = 0.00006# integral       — keeps centred over time
KD           = 0.005  # derivative     — damps oscillation
MAX_STEER    = 1.2    # rad/s max angular velocity
DERIV_ALPHA  = 0.60   # EMA filter on derivative (0=no filter, 1=frozen)

# Speed control
BASE_SPEED   = 0.40   # m/s on straights
MIN_SPEED    = 0.13   # m/s on sharp corners
KP_V         = 2.0    # speed proportional gain
KI_V         = 0.10   # speed integral gain

# Geometry
PIXEL_TO_M   = 0.0022 # m per pixel (lane 0.44m ≈ 200px at bottom)
# ═══════════════════════════════════════════════════════


class LKANode(Node):

    def __init__(self):
        super().__init__('lka_node')

        # ── Runtime state ──────────────────────────────────
        self._started        = False
        self._manual_active  = False
        self._current_speed  = 0.0
        self._frame_count    = 0

        # Lateral PID
        self._lat_integral   = 0.0
        self._lat_prev_err   = 0.0
        self._lat_deriv_f    = 0.0
        self._last_t         = self.get_clock().now()

        # Speed PID
        self._spd_integral   = 0.0
        self._spd_cmd        = BASE_SPEED

        # Lane tracker (persistent across frames)
        self._left_base      = 150   # starting guess: left lane at x=150px
        self._right_base     = 490   # starting guess: right lane at x=490px
        self._lane_width_px  = 340   # tracked lane width in pixels

        self._bridge = CvBridge() if _HAVE_BRIDGE else None

        # ── ROS subscribers ────────────────────────────────
        self.create_subscription(
            Image,    '/lka_car/camera/image_raw', self._image_cb, 5)
        self.create_subscription(
            Odometry, '/lka_car/odom',             self._odom_cb,  10)
        self.create_subscription(
            String,   '/start_lka',                self._start_cb, 10)
        self.create_subscription(
            String,   '/stop_demo',                self._stop_cb,  10)
        self.create_subscription(
            String,   '/manual_override',          self._manual_cb, 10)

        # ── ROS publishers ─────────────────────────────────
        self._cmd_pub    = self.create_publisher(Twist,  '/lka_car/cmd_vel',     10)
        self._status_pub = self.create_publisher(String, '/lka/status',           10)
        self._debug_pub  = self.create_publisher(Image,  '/lka_car/camera/debug', 5)

        self.get_logger().info('=' * 60)
        self.get_logger().info('  LKA Node v3  —  Width-filtered sliding window PID')
        self.get_logger().info(f'  Threshold={THRESH_VAL}  Erode={ERODE_ITER}  Dilate={DILATE_ITER}')
        self.get_logger().info(f'  PID: KP={KP} KI={KI} KD={KD}  MaxSteer={MAX_STEER}')
        self.get_logger().info(f'  Speed: {MIN_SPEED}..{BASE_SPEED} m/s')
        self.get_logger().info('  Waiting for /start_lka ...')
        self.get_logger().info('=' * 60)

    # ── Callbacks ──────────────────────────────────────────────────────────

    def _odom_cb(self, msg: Odometry):
        self._current_speed = msg.twist.twist.linear.x

    def _start_cb(self, msg: String):
        if msg.data.lower() == 'start' and not self._manual_active:
            self._started       = True
            self._lat_integral  = 0.0
            self._lat_prev_err  = 0.0
            self._lat_deriv_f   = 0.0
            self._spd_integral  = 0.0
            self._spd_cmd       = BASE_SPEED
            self.get_logger().warn('▶ LKA STARTED')

    def _stop_cb(self, msg: String):
        if msg.data.lower() == 'stop':
            self._started = False
            self._cmd_pub.publish(Twist())
            self.get_logger().warn('■ LKA STOPPED')

    def _manual_cb(self, msg: String):
        self._manual_active = (msg.data.lower() == 'on')
        if self._manual_active:
            self._started = False

    # ── Core image pipeline ────────────────────────────────────────────────

    def _image_cb(self, msg: Image):
        if not self._started:
            return

        self._frame_count += 1

        # ── 1. Decode ───────────────────────────────────
        if self._bridge:
            try:
                frame = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
            except Exception as e:
                self.get_logger().error(f'Bridge: {e}')
                return
        else:
            arr   = np.frombuffer(msg.data, dtype=np.uint8)
            frame = arr.reshape((msg.height, msg.width, 3))
            if msg.encoding == 'rgb8':
                frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

        h, w = frame.shape[:2]   # 480 × 640

        # ── 2. Grayscale + blur ─────────────────────────
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)

        # ── 3. Binary threshold ─────────────────────────
        # Lane markings ≈ 240+, black road ≈ 20-50, brown dirt ≈ 110-150
        # Threshold=175 cleanly separates lane markings from everything else
        _, binary = cv2.threshold(blur, THRESH_VAL, 255, cv2.THRESH_BINARY)

        # ── 4. Width filter (kills thin lines / cracks) ─
        # Erosion removes features narrower than ~(2*ERODE_ITER+1) px
        # Dilation restores the thick markings
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 1))
        # Horizontal-only kernel: only kills horizontally thin features
        # Lane markings run diagonally but are wide; thin artifacts are narrow
        eroded  = cv2.erode(binary,  kernel, iterations=ERODE_ITER)
        cleaned = cv2.dilate(eroded, kernel, iterations=DILATE_ITER)

        # ── 5. ROI: bottom 58% ──────────────────────────
        roi_top = int(h * (1.0 - ROI_FRAC))   # row ~202
        roi     = cleaned[roi_top:, :]
        roi_h, roi_w = roi.shape               # ~278 × 640

        # ── 6. Histogram base detection ─────────────────
        # Use bottom 30% of ROI (most reliable, closest to car)
        hist_zone = roi[int(roi_h * 0.7):, :]
        hist      = np.sum(hist_zone, axis=0).astype(np.float32)

        # Smooth histogram
        hist_s = cv2.GaussianBlur(hist.reshape(1, -1),
                                  (1, 31), 0).flatten()

        mid = roi_w // 2   # 320

        left_hist  = hist_s[:mid]
        right_hist = hist_s[mid:]

        if np.max(left_hist) > 500:
            new_l = int(np.argmax(left_hist))
            self._left_base = int(0.6 * self._left_base + 0.4 * new_l)

        if np.max(right_hist) > 500:
            new_r = int(np.argmax(right_hist)) + mid
            self._right_base = int(0.6 * self._right_base + 0.4 * new_r)

        # ── 7. Sliding windows ───────────────────────────
        win_h   = roi_h // N_WINDOWS
        left_x  = self._left_base
        right_x = self._right_base

        left_pts  = []   # (x, y_in_roi)
        right_pts = []
        l_count   = 0
        r_count   = 0

        # Debug image (colour version of ROI)
        dbg = cv2.cvtColor(roi, cv2.COLOR_GRAY2BGR)

        for win in range(N_WINDOWS):
            y_lo = roi_h - (win + 1) * win_h
            y_hi = roi_h - win * win_h

            xl_lo = max(0,     left_x  - MARGIN)
            xl_hi = min(roi_w, left_x  + MARGIN)
            xr_lo = max(0,     right_x - MARGIN)
            xr_hi = min(roi_w, right_x + MARGIN)

            cv2.rectangle(dbg, (xl_lo, y_lo), (xl_hi, y_hi), (0, 200, 0),  1)
            cv2.rectangle(dbg, (xr_lo, y_lo), (xr_hi, y_hi), (0, 0, 200),  1)

            slice_l = roi[y_lo:y_hi, xl_lo:xl_hi]
            slice_r = roi[y_lo:y_hi, xr_lo:xr_hi]

            pix_l = np.where(slice_l > 0)
            pix_r = np.where(slice_r > 0)

            y_mid = (y_lo + y_hi) // 2

            if len(pix_l[1]) >= MINPIX:
                cx_l = int(np.mean(pix_l[1])) + xl_lo
                left_pts.append((cx_l, y_mid))
                left_x  = cx_l
                l_count += 1
                cv2.circle(dbg, (cx_l, y_mid), 5, (0, 255, 0), -1)

            if len(pix_r[1]) >= MINPIX:
                cx_r = int(np.mean(pix_r[1])) + xr_lo
                right_pts.append((cx_r, y_mid))
                right_x  = cx_r
                r_count += 1
                cv2.circle(dbg, (cx_r, y_mid), 5, (0, 0, 255), -1)

        # ── 8. Lane centre & error ───────────────────────
        lateral_err_px = 0.0
        curvature      = 0.0
        state          = 'SEARCHING'

        img_cx = roi_w / 2.0   # 320.0

        if l_count >= 3 and r_count >= 3:
            state = 'FOLLOWING'

            # Update tracked lane width
            w_px = right_pts[-1][0] - left_pts[-1][0]
            if 100 < w_px < 550:
                self._lane_width_px = int(0.8*self._lane_width_px + 0.2*w_px)

            lane_cx_bot = (left_pts[-1][0] + right_pts[-1][0]) / 2.0
            lane_cx_top = (left_pts[0][0]  + right_pts[0][0])  / 2.0
            lateral_err_px = lane_cx_bot - img_cx

            # Curvature: how much does lane centre shift top→bottom
            curvature = abs(lane_cx_top - lane_cx_bot) / roi_h
            curvature = min(1.0, curvature * 3.5)

            # Draw lane centre
            cv2.line(dbg, (int(lane_cx_bot), roi_h-5),
                          (int(lane_cx_top), 5), (0, 255, 255), 2)
            cv2.line(dbg, (int(img_cx), roi_h-5),
                          (int(img_cx), roi_h-30), (255, 200, 0), 2)

        elif l_count >= 3:
            state = 'LEFT_ONLY'
            lane_cx = left_pts[-1][0] + self._lane_width_px // 2
            lateral_err_px = lane_cx - img_cx
            curvature = 0.35

        elif r_count >= 3:
            state = 'RIGHT_ONLY'
            lane_cx = right_pts[-1][0] - self._lane_width_px // 2
            lateral_err_px = lane_cx - img_cx
            curvature = 0.35

        else:
            state = 'SEARCHING'
            curvature = 0.5

        # ── 9. Lateral PID ──────────────────────────────
        now = self.get_clock().now()
        dt  = (now - self._last_t).nanoseconds * 1e-9
        dt  = max(0.01, min(0.2, dt))
        self._last_t = now

        err = lateral_err_px

        self._lat_integral += err * dt
        self._lat_integral  = max(-300.0, min(300.0, self._lat_integral))

        raw_d = (err - self._lat_prev_err) / dt
        self._lat_deriv_f = (DERIV_ALPHA  * self._lat_deriv_f +
                             (1-DERIV_ALPHA) * raw_d)
        self._lat_prev_err = err

        steer = -(KP * err +
                  KI * self._lat_integral +
                  KD * self._lat_deriv_f)
        steer = max(-MAX_STEER, min(MAX_STEER, steer))

        if state == 'SEARCHING':
            steer = 0.0
            self._lat_integral = 0.0

        # ── 10. Speed control ────────────────────────────
        target_v = BASE_SPEED - (BASE_SPEED - MIN_SPEED) * curvature
        if state == 'SEARCHING':
            target_v = MIN_SPEED * 0.6

        spd_err = target_v - self._current_speed
        self._spd_integral += spd_err * dt
        self._spd_integral  = max(-1.0, min(1.0, self._spd_integral))
        self._spd_cmd += (KP_V * spd_err + KI_V * self._spd_integral) * dt
        self._spd_cmd  = max(MIN_SPEED * 0.5, min(BASE_SPEED, self._spd_cmd))

        # ── 11. Publish cmd_vel ──────────────────────────
        cmd = Twist()
        cmd.linear.x  = self._spd_cmd
        cmd.angular.z = steer
        self._cmd_pub.publish(cmd)

        # ── 12. Publish status ───────────────────────────
        s = String()
        s.data = (f'{state}|{err:.1f}px|{self._spd_cmd:.3f}m/s|'
                  f'steer={steer:.3f}|L{l_count}R{r_count}|'
                  f'curv={curvature:.2f}|w={self._lane_width_px}px')
        self._status_pub.publish(s)

        # ── 13. Debug image (every 3rd frame) ────────────
        if self._frame_count % 3 == 0 and self._bridge:
            col = {'FOLLOWING': (0,255,0),
                   'LEFT_ONLY': (0,200,255),
                   'RIGHT_ONLY':(0,200,255),
                   'SEARCHING': (0,0,255)}.get(state, (255,255,255))
            cv2.putText(dbg, state,
                        (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2)
            cv2.putText(dbg, f'err={err:.0f}px  str={steer:.3f}',
                        (8, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (255,255,255), 1)
            cv2.putText(dbg, f'v={self._spd_cmd:.2f}  curv={curvature:.2f}',
                        (8, 66), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (255,255,255), 1)
            cv2.putText(dbg, f'L{l_count}/{N_WINDOWS} R{r_count}/{N_WINDOWS}  w={self._lane_width_px}px',
                        (8, 86), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (180,180,180), 1)
            try:
                dm = self._bridge.cv2_to_imgmsg(dbg, encoding='bgr8')
                dm.header = msg.header
                self._debug_pub.publish(dm)
            except Exception:
                pass

        # Log state changes only
        if self._frame_count % 50 == 1:
            self.get_logger().info(
                f'[{state}] err={err:.0f}px str={steer:.3f} '
                f'v={self._spd_cmd:.2f} curv={curvature:.2f} '
                f'L{l_count}R{r_count}')

    def destroy_node(self):
        self._cmd_pub.publish(Twist())
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LKANode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
