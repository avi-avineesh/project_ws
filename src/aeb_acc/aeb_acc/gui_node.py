#!/usr/bin/env python3
"""
ADAS GUI Node  v6
=================
Dark-themed Tkinter dashboard with:
  • LKA panel (top, full-width, green accent)
  • AEB + ACC panel (bottom row)
  • Manual D-pad + WASD (V1/V2/LEAD/LKA vehicle selector)
  • Live speed bars, distance readouts, state indicators

LKA topics:  /start_lka  /lka_car/cmd_vel  /lka_car/odom  /lka/status
AEB topics:  /start_aeb  /ego_aeb/cmd_vel  /ego_aeb/odom  /aeb_status
ACC topics:  /start_acc  /ego_acc/cmd_vel  /ego_acc/odom  /acc_status
"""
import rclpy
import math
import threading
import time
import subprocess
import tkinter as tk
from tkinter import font as tkfont
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan


# ── Shared global state (thread-safe via lock) ────────────────────────────────
class GS:
    lock = threading.Lock()
    v1_speed  = 0.0;  v2_speed  = 0.0;  lv_speed  = 0.0;  lka_speed = 0.0
    v1_dist   = float('inf');  v2_dist   = float('inf')
    lka_x     = 0.0;  lka_y = 0.0
    aeb_state = 'IDLE';  acc_state = 'IDLE';  lka_state = 'IDLE'
    lka_lat_err = 0.0;  lka_steer = 0.0


# ── Colour palette ────────────────────────────────────────────────────────────
C = dict(
    bg='#0d0d1a', panel='#141428', panel2='#0f1f0f',
    border='#1e1e3c',
    green='#00e676', yellow='#ffea00', red='#ff1744',
    cyan='#00e5ff', white='#e8e8ff', grey='#3a3a5c',
    v1='#e040fb', v2='#40c4ff', lv='#ff9800', lka='#69ff47',
    lka_dark='#1a2e12',
)


def gz_set_pose(name: str, x: float, y: float, z: float,
                world: str = 'lka_world'):
    req = (f'name: "{name}", '
           f'pose: {{position: {{x: {x}, y: {y}, z: {z}}}}}')
    subprocess.Popen([
        'gz', 'service', '-s', f'/world/{world}/set_pose',
        '--reqtype', 'gz.msgs.Pose',
        '--reptype', 'gz.msgs.Boolean',
        '--timeout', '2000', '--req', req
    ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


class GUINode(Node):

    def __init__(self):
        super().__init__('gui_node')

        # ── Publishers ────────────────────────────────────────────
        self._pubs = {
            'V1':  self.create_publisher(Twist,  '/ego_aeb/cmd_vel',      10),
            'V2':  self.create_publisher(Twist,  '/ego_acc/cmd_vel',      10),
            'LV':  self.create_publisher(Twist,  '/lead_vehicle/cmd_vel', 10),
            'LKA': self.create_publisher(Twist,  '/lka_car/cmd_vel',      10),
        }
        self._start_aeb  = self.create_publisher(String, '/start_aeb',    10)
        self._start_acc  = self.create_publisher(String, '/start_acc',    10)
        self._start_lka  = self.create_publisher(String, '/start_lka',    10)
        self._stop_pub   = self.create_publisher(String, '/stop_demo',    10)
        self._manual_pub = self.create_publisher(String, '/manual_override', 10)

        # ── Subscribers ───────────────────────────────────────────
        def odom_cb(key, field):
            def cb(m): GS.lock.acquire(); setattr(GS, field, abs(m.twist.twist.linear.x)); GS.lock.release()
            return cb

        self.create_subscription(Odometry, '/ego_aeb/odom',       odom_cb('V1', 'v1_speed'), 10)
        self.create_subscription(Odometry, '/ego_acc/odom',       odom_cb('V2', 'v2_speed'), 10)
        self.create_subscription(Odometry, '/lead_vehicle/odom',  odom_cb('LV', 'lv_speed'), 10)
        self.create_subscription(Odometry, '/lka_car/odom',       self._lka_odom_cb,          10)

        def lidar_cb(field):
            def cb(m):
                r = [x for x in m.ranges if math.isfinite(x) and m.range_min < x < m.range_max]
                with GS.lock: setattr(GS, field, min(r) if r else float('inf'))
            return cb

        self.create_subscription(LaserScan, '/ego_aeb/lidar_range', lidar_cb('v1_dist'), 10)
        self.create_subscription(LaserScan, '/ego_acc/lidar_range', lidar_cb('v2_dist'), 10)
        self.create_subscription(String,    '/aeb_status',          self._aeb_stat_cb,   10)
        self.create_subscription(String,    '/acc_status',          self._acc_stat_cb,   10)
        self.create_subscription(String,    '/lka/status',          self._lka_stat_cb,   10)

    def _lka_odom_cb(self, m):
        with GS.lock:
            GS.lka_speed = abs(m.twist.twist.linear.x)
            GS.lka_x     = m.pose.pose.position.x
            GS.lka_y     = m.pose.pose.position.y

    def _aeb_stat_cb(self, m):
        parts = m.data.split('|')
        with GS.lock: GS.aeb_state = parts[0] if parts else 'IDLE'

    def _acc_stat_cb(self, m):
        parts = m.data.split('|')
        with GS.lock: GS.acc_state = parts[0] if parts else 'IDLE'

    def _lka_stat_cb(self, m):
        parts = m.data.split('|')
        with GS.lock:
            GS.lka_state = parts[0] if len(parts) > 0 else 'IDLE'
            try:    GS.lka_lat_err = float(parts[1]) if len(parts) > 1 else 0.0
            except: GS.lka_lat_err = 0.0
            try:    GS.lka_steer   = float(parts[3]) if len(parts) > 3 else 0.0
            except: GS.lka_steer   = 0.0

    def send(self, vehicle: str, lx: float, az: float):
        msg = Twist(); msg.linear.x = lx; msg.angular.z = az
        self._pubs[vehicle].publish(msg)

    def _str_pub(self, publisher, data: str):
        m = String(); m.data = data; publisher.publish(m)

    def pub_start_lka(self):  self._str_pub(self._start_lka, 'start')
    def pub_start_aeb(self):  self._str_pub(self._start_aeb, 'start')
    def pub_start_acc(self):  self._str_pub(self._start_acc, 'start')
    def pub_stop(self):       self._str_pub(self._stop_pub,  'stop')

    def set_manual(self, on: bool):
        self._str_pub(self._manual_pub, 'on' if on else 'off')


# ── GUI ───────────────────────────────────────────────────────────────────────

class ADASGUI:

    def __init__(self, root: tk.Tk, node: GUINode):
        self.root    = root
        self.node    = node
        self._mode   = 'MANUAL'
        self._veh    = 'LKA'
        self._keys   = set()
        self._timers = {}

        root.title('ADAS Control Panel v6')
        root.configure(bg=C['bg'])
        root.geometry('900x820')
        root.resizable(False, False)
        root.bind('<KeyPress>',   self._kp)
        root.bind('<KeyRelease>', self._kr)

        self._HF = tkfont.Font(family='Courier', size=10, weight='bold')
        self._SF = tkfont.Font(family='Courier', size=9)
        self._TF = tkfont.Font(family='Courier', size=14, weight='bold')
        self._BF = tkfont.Font(family='Courier', size=9, weight='bold')

        self._build()
        self._update()

    # ─────────────────────────────────────────────────────────────────────────
    def _build(self):
        # Title
        tk.Label(self.root, text='██  ADAS CONTROL PANEL  v6  ██',
                 font=self._TF, bg=C['bg'], fg=C['cyan']).pack(pady=(8, 3))

        # Mode + vehicle row
        top = tk.Frame(self.root, bg=C['bg'])
        top.pack(fill='x', padx=12, pady=2)

        tk.Label(top, text='MODE:', font=self._HF, bg=C['bg'], fg=C['white']).pack(side='left')
        self._bm = tk.Button(top, text='MANUAL', width=9, font=self._HF,
                             bg=C['green'], fg='black', relief='flat',
                             command=lambda: self._set_mode('MANUAL'))
        self._bm.pack(side='left', padx=3)
        self._ba = tk.Button(top, text='AUTO', width=9, font=self._HF,
                             bg=C['grey'], fg=C['white'], relief='flat',
                             command=lambda: self._set_mode('AUTO'))
        self._ba.pack(side='left', padx=3)

        tk.Label(top, text='   CTRL:', font=self._HF, bg=C['bg'], fg=C['white']).pack(side='left')
        self._vbtns = {}
        for label, key, col in [
            ('LKA CAR', 'LKA', C['lka']),
            ('V1 AEB',  'V1',  C['v1']),
            ('V2 ACC',  'V2',  C['v2']),
            ('LEAD',    'LV',  C['lv']),
        ]:
            b = tk.Button(top, text=label, width=8, font=self._HF,
                          bg=col if key == 'LKA' else C['grey'],
                          fg='black' if key == 'LKA' else C['white'],
                          relief='flat',
                          command=lambda k=key: self._set_veh(k))
            b.pack(side='left', padx=2)
            self._vbtns[key] = b

        # ── LKA Panel ─────────────────────────────────────────────────────────
        self._lka_panel = tk.LabelFrame(
            self.root, text=' ► LKA — LANE KEEP ASSIST ',
            font=self._HF, bg=C['lka_dark'], fg=C['lka'],
            bd=2, relief='groove')
        self._lka_panel.pack(fill='x', padx=12, pady=(6, 3))
        self._build_lka(self._lka_panel)

        # ── AEB + ACC panels in a row ─────────────────────────────────────────
        mid = tk.Frame(self.root, bg=C['bg'])
        mid.pack(fill='both', expand=True, padx=12, pady=3)

        aeb_p = tk.LabelFrame(mid, text=' AEB — Auto Emergency Braking ',
            font=self._HF, bg=C['panel'], fg=C['v1'], bd=1, relief='groove')
        aeb_p.pack(side='left', fill='both', expand=True, padx=(0, 4))
        self._build_aeb(aeb_p)

        acc_p = tk.LabelFrame(mid, text=' ACC — Adaptive Cruise Control ',
            font=self._HF, bg=C['panel'], fg=C['v2'], bd=1, relief='groove')
        acc_p.pack(side='right', fill='both', expand=True, padx=(4, 0))
        self._build_acc(acc_p)

        # ── Manual D-pad ──────────────────────────────────────────────────────
        dpad_f = tk.LabelFrame(self.root, text=' Manual D-Pad (WASD/Arrows) ',
            font=self._HF, bg=C['panel'], fg=C['white'], bd=1, relief='groove')
        dpad_f.pack(fill='x', padx=12, pady=(3, 3))
        self._build_dpad(dpad_f)

        # Status bar
        self._sv = tk.StringVar(value='Ready')
        tk.Label(self.root, textvariable=self._sv, font=self._SF,
                 bg=C['bg'], fg=C['grey']).pack(pady=(2, 6))

    # ─────────────────────────────────────────────────────────────────────────
    def _build_lka(self, p):
        row1 = tk.Frame(p, bg=C['lka_dark'])
        row1.pack(fill='x', padx=8, pady=(6, 2))

        # Buttons
        bkw = dict(font=self._BF, relief='flat', width=10, height=1)
        self._lka_spawn_b = tk.Button(row1, text='SPAWN LKA CAR',
                                       bg='#1a4a10', fg=C['lka'], **bkw,
                                       command=self._spawn_lka)
        self._lka_spawn_b.pack(side='left', padx=3)

        self._lka_start_b = tk.Button(row1, text='START LKA',
                                       bg=C['lka'], fg='black', **bkw,
                                       command=self._start_lka)
        self._lka_start_b.pack(side='left', padx=3)

        self._lka_reset_b = tk.Button(row1, text='RESET',
                                       bg='#555555', fg=C['white'], **bkw,
                                       command=self._reset_lka)
        self._lka_reset_b.pack(side='left', padx=3)

        self._lka_stop_b  = tk.Button(row1, text='STOP LKA',
                                       bg=C['red'], fg='white', **bkw,
                                       command=self._stop_lka)
        self._lka_stop_b.pack(side='left', padx=3)

        # State label
        self._lka_state_v = tk.StringVar(value='IDLE')
        tk.Label(row1, textvariable=self._lka_state_v,
                 font=tkfont.Font(family='Courier', size=12, weight='bold'),
                 bg=C['lka_dark'], fg=C['lka'], width=16).pack(side='left', padx=10)

        # Speed bar + position
        row2 = tk.Frame(p, bg=C['lka_dark'])
        row2.pack(fill='x', padx=8, pady=(2, 6))

        tk.Label(row2, text='SPEED:', font=self._SF, bg=C['lka_dark'], fg=C['lka']).pack(side='left')
        self._lka_spd_v = tk.StringVar(value='0.00 m/s')
        tk.Label(row2, textvariable=self._lka_spd_v, width=9,
                 font=tkfont.Font(family='Courier', size=11, weight='bold'),
                 bg=C['lka_dark'], fg=C['white']).pack(side='left', padx=2)

        self._lka_bar_cv = tk.Canvas(row2, width=200, height=14,
                                      bg=C['border'], highlightthickness=0)
        self._lka_bar_cv.pack(side='left', padx=4)
        self._lka_bar_r = self._lka_bar_cv.create_rectangle(0, 0, 0, 14,
                                                              fill=C['lka'], outline='')

        tk.Label(row2, text='  POS:', font=self._SF, bg=C['lka_dark'], fg=C['lka']).pack(side='left')
        self._lka_pos_v = tk.StringVar(value='x=0.00 y=0.00')
        tk.Label(row2, textvariable=self._lka_pos_v, width=18,
                 font=self._SF, bg=C['lka_dark'], fg=C['white']).pack(side='left', padx=2)

        tk.Label(row2, text='  LAT_ERR:', font=self._SF, bg=C['lka_dark'], fg=C['lka']).pack(side='left')
        self._lka_err_v = tk.StringVar(value='0.0px')
        tk.Label(row2, textvariable=self._lka_err_v, width=8,
                 font=self._SF, bg=C['lka_dark'], fg=C['yellow']).pack(side='left', padx=2)

    # ─────────────────────────────────────────────────────────────────────────
    def _build_aeb(self, p):
        bf = dict(font=self._BF, relief='flat', width=9, height=1)

        row = tk.Frame(p, bg=C['panel'])
        row.pack(pady=(6, 4), padx=4)

        self._aeb_spawn_b = tk.Button(row, text='SPAWN', bg='#4a148c', fg='white', **bf,
                                       command=self._spawn_aeb_acc)
        self._aeb_spawn_b.pack(side='left', padx=2)
        self._aeb_start_b = tk.Button(row, text='START AEB', bg=C['v1'], fg='black', **bf,
                                       command=self._start_aeb)
        self._aeb_start_b.pack(side='left', padx=2)
        self._aeb_stop_b  = tk.Button(row, text='STOP', bg=C['red'], fg='white', **bf,
                                       command=self._stop_all)
        self._aeb_stop_b.pack(side='left', padx=2)

        # Speed bar
        tk.Label(p, text='V1 (AEB) SPEED', font=self._SF, bg=C['panel'], fg=C['v1']).pack()
        self._v1s_v = tk.StringVar(value='0.00 m/s')
        tk.Label(p, textvariable=self._v1s_v,
                 font=tkfont.Font(family='Courier', size=12, weight='bold'),
                 bg=C['panel'], fg=C['v1']).pack()
        self._v1_cv = tk.Canvas(p, width=200, height=12, bg=C['border'], highlightthickness=0)
        self._v1_cv.pack(pady=2)
        self._v1_r = self._v1_cv.create_rectangle(0, 0, 0, 12, fill=C['v1'], outline='')

        # AEB indicators
        ind = tk.Frame(p, bg=C['panel'])
        ind.pack(pady=(4, 4))
        self._aeb_dots = {}
        for i, (key, lbl, col) in enumerate([
            ('warn',    'WARNING', C['yellow']),
            ('partial', 'PARTIAL', C['yellow']),
            ('hard',    'HARD',    C['red']),
            ('stop',    'STOP',    C['red']),
        ]):
            f = tk.Frame(ind, bg=C['panel'])
            f.grid(row=i // 2, column=i % 2, padx=4, pady=1, sticky='w')
            cv = tk.Canvas(f, width=12, height=12, bg=C['panel'], highlightthickness=0)
            cv.pack(side='left')
            circle = cv.create_oval(1, 1, 11, 11, fill=C['grey'], outline='')
            tk.Label(f, text=lbl, font=self._SF, bg=C['panel'], fg=C['white']).pack(side='left')
            self._aeb_dots[key] = (cv, circle, col)

        # Distance
        df = tk.Frame(p, bg=C['panel'])
        df.pack()
        tk.Label(df, text='Dist:', font=self._SF, bg=C['panel'], fg=C['v1']).pack(side='left')
        self._v1d_v = tk.StringVar(value='∞')
        tk.Label(df, textvariable=self._v1d_v, font=self._SF, bg=C['panel'],
                 fg=C['white']).pack(side='left', padx=4)

    # ─────────────────────────────────────────────────────────────────────────
    def _build_acc(self, p):
        bf = dict(font=self._BF, relief='flat', width=9, height=1)

        row = tk.Frame(p, bg=C['panel'])
        row.pack(pady=(6, 4), padx=4)

        self._acc_start_b = tk.Button(row, text='START ACC', bg=C['v2'], fg='black', **bf,
                                       command=self._start_acc)
        self._acc_start_b.pack(side='left', padx=2)
        self._acc_stop_b  = tk.Button(row, text='STOP', bg=C['red'], fg='white', **bf,
                                       command=self._stop_all)
        self._acc_stop_b.pack(side='left', padx=2)

        # V2 speed
        tk.Label(p, text='V2 (ACC) SPEED', font=self._SF, bg=C['panel'], fg=C['v2']).pack()
        self._v2s_v = tk.StringVar(value='0.00 m/s')
        tk.Label(p, textvariable=self._v2s_v,
                 font=tkfont.Font(family='Courier', size=12, weight='bold'),
                 bg=C['panel'], fg=C['v2']).pack()
        self._v2_cv = tk.Canvas(p, width=200, height=12, bg=C['border'], highlightthickness=0)
        self._v2_cv.pack(pady=2)
        self._v2_r = self._v2_cv.create_rectangle(0, 0, 0, 12, fill=C['v2'], outline='')

        # Lead speed
        tk.Label(p, text='LEAD SPEED', font=self._SF, bg=C['panel'], fg=C['lv']).pack()
        self._lvs_v = tk.StringVar(value='0.00 m/s')
        tk.Label(p, textvariable=self._lvs_v,
                 font=tkfont.Font(family='Courier', size=11, weight='bold'),
                 bg=C['panel'], fg=C['lv']).pack()
        self._lv_cv = tk.Canvas(p, width=200, height=12, bg=C['border'], highlightthickness=0)
        self._lv_cv.pack(pady=2)
        self._lv_r = self._lv_cv.create_rectangle(0, 0, 0, 12, fill=C['lv'], outline='')

        # ACC indicators
        ind = tk.Frame(p, bg=C['panel'])
        ind.pack(pady=(4, 4))
        self._acc_dots = {}
        for i, (key, lbl, col) in enumerate([
            ('catch',  'CATCH UP', C['cyan']),
            ('follow', 'FOLLOW',   C['green']),
            ('hard',   'HARD',     C['red']),
            ('stop',   'STOP',     C['red']),
        ]):
            f = tk.Frame(ind, bg=C['panel'])
            f.grid(row=i // 2, column=i % 2, padx=4, pady=1, sticky='w')
            cv = tk.Canvas(f, width=12, height=12, bg=C['panel'], highlightthickness=0)
            cv.pack(side='left')
            circle = cv.create_oval(1, 1, 11, 11, fill=C['grey'], outline='')
            tk.Label(f, text=lbl, font=self._SF, bg=C['panel'], fg=C['white']).pack(side='left')
            self._acc_dots[key] = (cv, circle, col)

        df = tk.Frame(p, bg=C['panel'])
        df.pack()
        tk.Label(df, text='V2 Dist:', font=self._SF, bg=C['panel'], fg=C['v2']).pack(side='left')
        self._v2d_v = tk.StringVar(value='∞')
        tk.Label(df, textvariable=self._v2d_v, font=self._SF, bg=C['panel'],
                 fg=C['white']).pack(side='left', padx=4)

    # ─────────────────────────────────────────────────────────────────────────
    def _build_dpad(self, p):
        BF2 = tkfont.Font(family='Courier', size=13, weight='bold')
        bc = dict(width=4, height=2, font=BF2, relief='flat', activebackground='#1565c0')

        inner = tk.Frame(p, bg=C['panel'])
        inner.pack(pady=4)

        pad = tk.Frame(inner, bg=C['panel'])
        pad.pack(side='left', padx=12)

        tk.Button(pad, text='▲', bg=C['border'], fg=C['white'], **bc,
                  command=lambda: self._mcmd(0.5, 0.0)).grid(row=0, column=1, padx=2, pady=2)
        tk.Button(pad, text='◄', bg=C['border'], fg=C['white'], **bc,
                  command=lambda: self._mcmd(0.0, 0.6)).grid(row=1, column=0, padx=2, pady=2)
        tk.Button(pad, text='■', bg=C['red'], fg=C['white'], **bc,
                  command=lambda: self._mcmd(0.0, 0.0)).grid(row=1, column=1, padx=2, pady=2)
        tk.Button(pad, text='►', bg=C['border'], fg=C['white'], **bc,
                  command=lambda: self._mcmd(0.0, -0.6)).grid(row=1, column=2, padx=2, pady=2)
        tk.Button(pad, text='▼', bg=C['border'], fg=C['white'], **bc,
                  command=lambda: self._mcmd(-0.5, 0.0)).grid(row=2, column=1, padx=2, pady=2)

        info = tk.Frame(inner, bg=C['panel'])
        info.pack(side='left', padx=8)
        tk.Label(info, text='W/S = Forward/Reverse\nA/D = Left/Right\nSPACE = Stop',
                 font=self._SF, bg=C['panel'], fg=C['grey'], justify='left').pack()

        vinfo = tk.Frame(inner, bg=C['panel'])
        vinfo.pack(side='left', padx=8)
        self._vsel_lbl = tk.Label(vinfo, text='LKA CAR',
                                   font=tkfont.Font(family='Courier', size=10, weight='bold'),
                                   bg=C['panel'], fg=C['lka'])
        self._vsel_lbl.pack()
        self._vsel_spd = tk.StringVar(value='0.00 m/s')
        tk.Label(vinfo, textvariable=self._vsel_spd,
                 font=tkfont.Font(family='Courier', size=16, weight='bold'),
                 bg=C['panel'], fg=C['green']).pack()

    # ─────────────────────────────────────────────────────────────────────────
    # Mode / Vehicle
    # ─────────────────────────────────────────────────────────────────────────

    def _set_mode(self, mode: str):
        self._mode = mode
        if mode == 'MANUAL':
            self._bm.configure(bg=C['green'], fg='black')
            self._ba.configure(bg=C['grey'],  fg=C['white'])
            self.node.set_manual(True)
            self._sv.set('MANUAL — use WASD or D-pad')
        else:
            self._bm.configure(bg=C['grey'],  fg=C['white'])
            self._ba.configure(bg=C['cyan'],  fg='black')
            self.node.set_manual(False)
            self._sv.set('AUTO — Spawn → Start')

    def _set_veh(self, v: str):
        self._veh = v
        col_map  = {'V1': C['v1'], 'V2': C['v2'], 'LV': C['lv'], 'LKA': C['lka']}
        lbl_map  = {'V1': 'V1 AEB', 'V2': 'V2 ACC', 'LV': 'LEAD VEH', 'LKA': 'LKA CAR'}
        for key, btn in self._vbtns.items():
            if key == v:
                btn.configure(bg=col_map[key], fg='black')
            else:
                btn.configure(bg=C['grey'], fg=C['white'])
        self._vsel_lbl.configure(text=lbl_map[v], fg=col_map[v])

    # ─────────────────────────────────────────────────────────────────────────
    # Manual control
    # ─────────────────────────────────────────────────────────────────────────

    def _mcmd(self, lx: float, az: float):
        if self._mode == 'MANUAL':
            self.node.send(self._veh, lx, az)

    def _kp(self, e):
        self._keys.add(e.keysym.lower())
        self._hkeys()

    def _kr(self, e):
        self._keys.discard(e.keysym.lower())
        self._hkeys()

    def _hkeys(self):
        if self._mode != 'MANUAL':
            return
        lx, az = 0.0, 0.0
        if 'w' in self._keys or 'up'    in self._keys: lx =  0.5
        if 's' in self._keys or 'down'  in self._keys: lx = -0.5
        if 'a' in self._keys or 'left'  in self._keys: az =  0.6
        if 'd' in self._keys or 'right' in self._keys: az = -0.6
        if 'space' in self._keys: lx, az = 0.0, 0.0
        self.node.send(self._veh, lx, az)

    # ─────────────────────────────────────────────────────────────────────────
    # LKA Actions
    # ─────────────────────────────────────────────────────────────────────────

    def _spawn_lka(self):
        self._sv.set('Spawning LKA car ...')
        self.node.pub_stop()

        def do_spawn():
            time.sleep(0.3)
            # Call spawn_car_ns with lka_car params
            import subprocess as sp
            sp.run([
                'ros2', 'run', 'autonomous_car', 'spawn_car_ns',
                '--ros-args',
                '-p', 'ns:=lka_car',
                '-p', 'x:=-4.0',
                '-p', 'y:=0.0',
                '-p', 'z:=0.15',
                '-p', 'yaw:=0.0',
                '-p', 'world:=lka_world',
            ], timeout=12)
            self.root.after(0, lambda: self._sv.set('LKA car spawned — press START LKA'))

        threading.Thread(target=do_spawn, daemon=True).start()

    def _start_lka(self):
        self.node.pub_start_lka()
        self._lka_start_b.configure(bg=C['grey'], state='disabled')
        self._sv.set('LKA running — watching /lka_car/camera/debug ...')

    def _reset_lka(self):
        self.node.pub_stop()
        self.node.send('LKA', 0.0, 0.0)
        self._lka_start_b.configure(bg=C['lka'], fg='black', state='normal')
        # Teleport back to spawn
        gz_set_pose('lka_car', -4.0, 0.0, 0.15, world='lka_world')
        self._sv.set('LKA reset')

    def _stop_lka(self):
        self.node.pub_stop()
        self.node.send('LKA', 0.0, 0.0)
        self._lka_start_b.configure(bg=C['lka'], fg='black', state='normal')
        self._sv.set('LKA stopped')

    # ─────────────────────────────────────────────────────────────────────────
    # AEB / ACC Actions
    # ─────────────────────────────────────────────────────────────────────────

    def _spawn_aeb_acc(self):
        self.node.pub_stop()
        for v in ['V1', 'V2', 'LV']:
            self.node.send(v, 0.0, 0.0)
        self._sv.set('Resetting AEB/ACC positions ...')

        def do_reset():
            time.sleep(0.4)
            gz_set_pose('ego_aeb',      0.3, -1.25, 0.15, world='lka_world')
            time.sleep(0.3)
            gz_set_pose('ego_acc',      0.3,  1.25, 0.15, world='lka_world')
            time.sleep(0.3)
            gz_set_pose('lead_vehicle', 4.3,  1.25, 0.06, world='lka_world')
            self.root.after(0, lambda: self._sv.set('AEB/ACC cars reset'))

        threading.Thread(target=do_reset, daemon=True).start()

    def _start_aeb(self):
        self.node.pub_start_aeb()
        self._aeb_start_b.configure(bg=C['grey'], state='disabled')
        self._sv.set('AEB running')
        t = threading.Timer(35.0, lambda: self.root.after(
            0, lambda: self._aeb_start_b.configure(bg=C['v1'], fg='black', state='normal')))
        t.daemon = True; t.start()

    def _start_acc(self):
        self.node.pub_start_acc()
        self._acc_start_b.configure(bg=C['grey'], state='disabled')
        self._sv.set('ACC running')
        t = threading.Timer(35.0, lambda: self.root.after(
            0, lambda: self._acc_start_b.configure(bg=C['v2'], fg='black', state='normal')))
        t.daemon = True; t.start()

    def _stop_all(self):
        self.node.pub_stop()
        for v in ['V1', 'V2', 'LV', 'LKA']:
            self.node.send(v, 0.0, 0.0)
        self._aeb_start_b.configure(bg=C['v1'], fg='black', state='normal')
        self._acc_start_b.configure(bg=C['v2'], fg='black', state='normal')
        self._lka_start_b.configure(bg=C['lka'], fg='black', state='normal')
        self._sv.set('ALL STOPPED')

    # ─────────────────────────────────────────────────────────────────────────
    # Update loop — 10Hz
    # ─────────────────────────────────────────────────────────────────────────

    def _update(self):
        with GS.lock:
            v1s  = GS.v1_speed;  v2s  = GS.v2_speed
            lvs  = GS.lv_speed;  lkas = GS.lka_speed
            v1d  = GS.v1_dist;   v2d  = GS.v2_dist
            lkax = GS.lka_x;     lkay = GS.lka_y
            aeb  = GS.aeb_state; acc  = GS.acc_state
            lka  = GS.lka_state
            lerr = GS.lka_lat_err

        # LKA panel
        self._lka_state_v.set(lka)
        self._lka_spd_v.set(f'{lkas:.2f} m/s')
        lka_bar = int(min(lkas, 0.5) / 0.5 * 200)
        self._lka_bar_cv.coords(self._lka_bar_r, 0, 0, lka_bar, 14)
        lka_col = C['red'] if lkas > 0.38 else C['yellow'] if lkas > 0.2 else C['lka']
        self._lka_bar_cv.itemconfig(self._lka_bar_r, fill=lka_col)
        self._lka_pos_v.set(f'x={lkax:.2f} y={lkay:.2f}')
        self._lka_err_v.set(f'{lerr:+.1f}px')

        # AEB panel
        self._v1s_v.set(f'{v1s:.2f} m/s')
        bw = int(min(v1s, 1.0) * 200)
        self._v1_cv.coords(self._v1_r, 0, 0, bw, 12)
        self._v1d_v.set(f'{v1d:.2f}m' if v1d < 99 else '∞')

        aeb_checks = {
            'warn':    'WARNING' in aeb,
            'partial': 'PARTIAL' in aeb,
            'hard':    'HARD'    in aeb,
            'stop':    'STOP'    in aeb,
        }
        for k, active in aeb_checks.items():
            cv, circle, col = self._aeb_dots[k]
            cv.itemconfig(circle, fill=col if active else C['grey'])

        # ACC panel
        self._v2s_v.set(f'{v2s:.2f} m/s')
        bw2 = int(min(v2s, 1.0) * 200)
        self._v2_cv.coords(self._v2_r, 0, 0, bw2, 12)
        bwl = int(min(lvs, 1.0) * 200)
        self._lv_cv.coords(self._lv_r, 0, 0, bwl, 12)
        self._lvs_v.set(f'{lvs:.2f} m/s')
        self._v2d_v.set(f'{v2d:.2f}m' if v2d < 99 else '∞')

        acc_checks = {
            'catch':  'CATCH'  in acc,
            'follow': 'FOLLOW' in acc,
            'hard':   'HARD'   in acc,
            'stop':   'STOP'   in acc,
        }
        for k, active in acc_checks.items():
            cv, circle, col = self._acc_dots[k]
            cv.itemconfig(circle, fill=col if active else C['grey'])

        # Manual selected vehicle speed
        spd_map = {'V1': v1s, 'V2': v2s, 'LV': lvs, 'LKA': lkas}
        self._vsel_spd.set(f'{spd_map[self._veh]:.2f} m/s')

        self.root.after(100, self._update)


# ── Entry point ───────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = GUINode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    root = tk.Tk()
    ADASGUI(root, node)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
