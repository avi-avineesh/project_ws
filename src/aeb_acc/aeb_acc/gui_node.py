#!/usr/bin/env python3
"""
ADAS GUI Node v4
================
- Manual mode: V1 / V2 / LEAD vehicle selector with D-pad
- Auto mode: Spawn, Start AEB, Start ACC, Stop All
- ACC indicators + AEB indicators
- Speed bars for both ego cars
"""
import rclpy, math, threading, time, subprocess
import tkinter as tk
from tkinter import font
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan


class GS:
    v1_speed  = 0.0
    v2_speed  = 0.0
    lv_speed  = 0.0
    v1_dist   = float('inf')
    v2_dist   = float('inf')
    aeb_state = 'IDLE'
    acc_state = 'IDLE'
    lock      = threading.Lock()


class GUINode(Node):

    def __init__(self):
        super().__init__('gui_node')

        self.v1_cmd     = self.create_publisher(Twist,  '/ego_aeb/cmd_vel',     10)
        self.v2_cmd     = self.create_publisher(Twist,  '/ego_acc/cmd_vel',     10)
        self.lv_cmd     = self.create_publisher(Twist,  '/lead_vehicle/cmd_vel',10)
        self.start_aeb  = self.create_publisher(String, '/start_aeb',           10)
        self.start_acc  = self.create_publisher(String, '/start_acc',           10)
        self.stop_pub   = self.create_publisher(String, '/stop_demo',           10)
        self.manual_pub = self.create_publisher(String, '/manual_override',     10)

        self.create_subscription(Odometry,  '/ego_aeb/odom',        self._v1_odom,  10)
        self.create_subscription(Odometry,  '/ego_acc/odom',        self._v2_odom,  10)
        self.create_subscription(Odometry,  '/lead_vehicle/odom',   self._lv_odom,  10)
        self.create_subscription(LaserScan, '/ego_aeb/lidar_range', self._v1_lidar, 10)
        self.create_subscription(LaserScan, '/ego_acc/lidar_range', self._v2_lidar, 10)
        self.create_subscription(String,    '/aeb_status',          self._aeb_stat, 10)
        self.create_subscription(String,    '/acc_status',          self._acc_stat, 10)

    def _v1_odom(self, m):
        with GS.lock: GS.v1_speed = abs(m.twist.twist.linear.x)
    def _v2_odom(self, m):
        with GS.lock: GS.v2_speed = abs(m.twist.twist.linear.x)
    def _lv_odom(self, m):
        with GS.lock: GS.lv_speed = abs(m.twist.twist.linear.x)
    def _v1_lidar(self, m):
        r = [x for x in m.ranges if math.isfinite(x) and m.range_min < x < m.range_max]
        with GS.lock: GS.v1_dist = min(r) if r else float('inf')
    def _v2_lidar(self, m):
        r = [x for x in m.ranges if math.isfinite(x) and m.range_min < x < m.range_max]
        with GS.lock: GS.v2_dist = min(r) if r else float('inf')
    def _aeb_stat(self, m):
        with GS.lock: GS.aeb_state = m.data.split('|')[0]
    def _acc_stat(self, m):
        with GS.lock: GS.acc_state = m.data.split('|')[0]

    def send_manual(self, vehicle, lx, az):
        msg = Twist(); msg.linear.x = lx; msg.angular.z = az
        {'V1': self.v1_cmd, 'V2': self.v2_cmd, 'LV': self.lv_cmd}[vehicle].publish(msg)

    def pub_start_aeb(self):
        m = String(); m.data = 'start'; self.start_aeb.publish(m)
    def pub_start_acc(self):
        m = String(); m.data = 'start'; self.start_acc.publish(m)
    def pub_stop(self):
        m = String(); m.data = 'stop';  self.stop_pub.publish(m)
    def set_manual_mode(self, on):
        m = String(); m.data = 'on' if on else 'off'; self.manual_pub.publish(m)


C = dict(
    bg='#0d0d1a', panel='#141428', border='#1e1e3c',
    green='#00e676', yellow='#ffea00', red='#ff1744',
    cyan='#00e5ff', white='#e8e8ff', grey='#3a3a5c',
    v1='#e040fb', v2='#40c4ff', lv='#ff9800',
)


def gz_set_pose(name, x, y, z):
    req = f'name: "{name}", pose: {{position: {{x: {x}, y: {y}, z: {z}}}}}'
    subprocess.Popen([
        'gz', 'service', '-s', '/world/aeb_world/set_pose',
        '--reqtype', 'gz.msgs.Pose',
        '--reptype', 'gz.msgs.Boolean',
        '--timeout', '2000', '--req', req
    ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


class ADASGUI:

    def __init__(self, root, node: GUINode):
        self.root     = root
        self.node     = node
        self._mode    = 'MANUAL'
        self._vehicle = 'V1'
        self._keys    = set()
        self._aeb_running = False
        self._acc_running = False
        self._aeb_timer = self._acc_timer = None

        root.title('ADAS Control Panel')
        root.configure(bg=C['bg'])
        root.geometry('860x720')
        root.resizable(False, False)
        root.bind('<KeyPress>',   self._kp)
        root.bind('<KeyRelease>', self._kr)

        self._build()
        self._update()

    # ─────────────────────────────────────────────────────────────────────────
    def _build(self):
        TF = font.Font(family='Courier', size=14, weight='bold')
        HF = font.Font(family='Courier', size=10, weight='bold')
        SF = font.Font(family='Courier', size=9)

        tk.Label(self.root, text='██  ADAS CONTROL PANEL  ██',
                 font=TF, bg=C['bg'], fg=C['cyan']).pack(pady=(10,4))

        # ── Mode row ─────────────────────────────────────────────────────
        tr = tk.Frame(self.root, bg=C['bg'])
        tr.pack(fill='x', padx=16, pady=2)
        tk.Label(tr, text='MODE:', font=HF, bg=C['bg'], fg=C['white']).pack(side='left', padx=(0,4))
        self._bmanu = tk.Button(tr, text='MANUAL', width=10, font=HF,
                                bg=C['green'], fg='black', relief='flat',
                                command=lambda: self._set_mode('MANUAL'))
        self._bmanu.pack(side='left', padx=3)
        self._bauto = tk.Button(tr, text='AUTO', width=10, font=HF,
                                bg=C['grey'], fg=C['white'], relief='flat',
                                command=lambda: self._set_mode('AUTO'))
        self._bauto.pack(side='left', padx=3)

        # ── Vehicle selector row ─────────────────────────────────────────
        vr = tk.Frame(self.root, bg=C['bg'])
        vr.pack(fill='x', padx=16, pady=2)
        tk.Label(vr, text='CTRL:', font=HF, bg=C['bg'], fg=C['white']).pack(side='left', padx=(0,4))

        self._bv1 = tk.Button(vr, text='V1  AEB', width=10, font=HF,
                               bg=C['v1'], fg='black', relief='flat',
                               command=lambda: self._set_vehicle('V1'))
        self._bv1.pack(side='left', padx=3)
        self._bv2 = tk.Button(vr, text='V2  ACC', width=10, font=HF,
                               bg=C['grey'], fg=C['white'], relief='flat',
                               command=lambda: self._set_vehicle('V2'))
        self._bv2.pack(side='left', padx=3)
        self._blv = tk.Button(vr, text='LEAD VEH', width=10, font=HF,
                               bg=C['grey'], fg=C['white'], relief='flat',
                               command=lambda: self._set_vehicle('LV'))
        self._blv.pack(side='left', padx=3)

        tk.Label(vr, text='  (WASD controls selected vehicle)',
                 font=SF, bg=C['bg'], fg=C['grey']).pack(side='left', padx=6)

        # ── Main panels ──────────────────────────────────────────────────
        mid = tk.Frame(self.root, bg=C['bg'])
        mid.pack(fill='both', expand=True, padx=16, pady=6)

        self._mpanel = tk.LabelFrame(mid, text=' MANUAL CONTROL ',
            font=HF, bg=C['panel'], fg=C['white'], bd=1, relief='groove')
        self._mpanel.pack(side='left', fill='both', expand=True, padx=(0,6))
        self._build_manual(self._mpanel, HF, SF)

        self._apanel = tk.LabelFrame(mid, text=' AUTONOMOUS ',
            font=HF, bg=C['panel'], fg=C['cyan'], bd=1, relief='groove')
        self._apanel.pack(side='right', fill='both', expand=True, padx=(6,0))
        self._build_auto(self._apanel, HF, SF)

        self._sv = tk.StringVar(value='Ready')
        tk.Label(self.root, textvariable=self._sv, font=SF,
                 bg=C['bg'], fg=C['grey']).pack(pady=(2,8))

        self._set_mode('MANUAL')

    # ─────────────────────────────────────────────────────────────────────────
    def _build_manual(self, p, HF, SF):
        BF2 = font.Font(family='Courier', size=13, weight='bold')
        bc  = dict(width=4, height=2, font=BF2, relief='flat',
                   activebackground='#1565c0')

        # ── D-pad ─────────────────────────────────────────────────────────
        tk.Label(p, text='D-PAD (or WASD)', font=SF,
                 bg=C['panel'], fg=C['grey']).pack(pady=(8,2))

        pad = tk.Frame(p, bg=C['panel'])
        pad.pack()

        tk.Button(pad, text='▲', bg=C['border'], fg=C['white'], **bc,
                  command=lambda: self._mcmd(0.6, 0.0)).grid(row=0, column=1, padx=3, pady=3)
        tk.Button(pad, text='◄', bg=C['border'], fg=C['white'], **bc,
                  command=lambda: self._mcmd(0.0, 0.6)).grid(row=1, column=0, padx=3, pady=3)
        tk.Button(pad, text='■', bg=C['red'],    fg=C['white'], **bc,
                  command=lambda: self._mcmd(0.0, 0.0)).grid(row=1, column=1, padx=3, pady=3)
        tk.Button(pad, text='►', bg=C['border'], fg=C['white'], **bc,
                  command=lambda: self._mcmd(0.0,-0.6)).grid(row=1, column=2, padx=3, pady=3)
        tk.Button(pad, text='▼', bg=C['border'], fg=C['white'], **bc,
                  command=lambda: self._mcmd(-0.6,0.0)).grid(row=2, column=1, padx=3, pady=3)

        tk.Label(p, text='W/S = Fwd/Rev\nA/D = Left/Right\nSpace = Stop',
                 font=SF, bg=C['panel'], fg=C['grey'], justify='center').pack(pady=(4,6))

        # ── Speed ─────────────────────────────────────────────────────────
        self._msel_lbl = tk.Label(p, text='V1 (AEB)',
                                   font=font.Font(family='Courier', size=9, weight='bold'),
                                   bg=C['panel'], fg=C['v1'])
        self._msel_lbl.pack()
        self._mspd_var = tk.StringVar(value='0.00 m/s')
        tk.Label(p, textvariable=self._mspd_var,
                 font=font.Font(family='Courier', size=18, weight='bold'),
                 bg=C['panel'], fg=C['green']).pack()
        self._mspd_cv = tk.Canvas(p, width=180, height=14, bg=C['border'], highlightthickness=0)
        self._mspd_cv.pack(pady=(2,4))
        self._mspd_r = self._mspd_cv.create_rectangle(0,0,0,14, fill=C['green'], outline='')

        # ── Lead vehicle quick controls ───────────────────────────────────
        tk.Label(p, text='── LEAD VEHICLE QUICK ──', font=SF,
                 bg=C['panel'], fg=C['lv']).pack(pady=(8,2))

        lv_row = tk.Frame(p, bg=C['panel'])
        lv_row.pack()
        lbc = dict(width=5, height=1, font=SF, relief='flat',
                   bg=C['border'], fg=C['white'], activebackground='#1565c0')

        tk.Button(lv_row, text='FWD', **lbc,
                  command=lambda: self.node.send_manual('LV', 0.5, 0.0)).pack(side='left', padx=2)
        tk.Button(lv_row, text='STOP', bg=C['red'], fg='white',
                  width=5, height=1, font=SF, relief='flat',
                  command=lambda: self.node.send_manual('LV', 0.0, 0.0)).pack(side='left', padx=2)
        tk.Button(lv_row, text='REV', **lbc,
                  command=lambda: self.node.send_manual('LV', -0.5, 0.0)).pack(side='left', padx=2)

        lv_row2 = tk.Frame(p, bg=C['panel'])
        lv_row2.pack(pady=(2,6))
        tk.Button(lv_row2, text='LEFT', **lbc,
                  command=lambda: self.node.send_manual('LV', 0.0, 0.5)).pack(side='left', padx=2)
        tk.Button(lv_row2, text='RIGHT', **lbc,
                  command=lambda: self.node.send_manual('LV', 0.0,-0.5)).pack(side='left', padx=2)

    # ─────────────────────────────────────────────────────────────────────────
    def _build_auto(self, p, HF, SF):
        BF3 = font.Font(family='Courier', size=9, weight='bold')

        # Action buttons
        bf = tk.Frame(p, bg=C['panel'])
        bf.pack(pady=(10,4), fill='x', padx=6)

        self._bspawn = tk.Button(bf, text='SPAWN\nCARS', width=7, font=BF3,
                                  bg='#4a148c', fg='white', relief='flat',
                                  command=self._spawn_cars)
        self._bspawn.grid(row=0, column=0, padx=3, pady=2)

        self._bstart_aeb = tk.Button(bf, text='START\nAEB', width=7, font=BF3,
                                      bg=C['v1'], fg='black', relief='flat',
                                      command=self._start_aeb)
        self._bstart_aeb.grid(row=0, column=1, padx=3, pady=2)

        self._bstart_acc = tk.Button(bf, text='START\nACC', width=7, font=BF3,
                                      bg=C['v2'], fg='black', relief='flat',
                                      command=self._start_acc)
        self._bstart_acc.grid(row=0, column=2, padx=3, pady=2)

        self._bstop = tk.Button(bf, text='STOP\nALL', width=7, font=BF3,
                                 bg=C['red'], fg='white', relief='flat',
                                 command=self._stop_all)
        self._bstop.grid(row=0, column=3, padx=3, pady=2)

        # Speed bars
        for lbl, vn, rn, cvn, col in [
            ('V1 (AEB) SPEED', '_v1spd', '_v1r', '_v1cv', C['v1']),
            ('V2 (ACC) SPEED', '_v2spd', '_v2r', '_v2cv', C['v2']),
            ('LEAD VEH SPEED', '_lvspd', '_lvr', '_lvcv', C['lv']),
        ]:
            tk.Label(p, text=lbl, font=SF, bg=C['panel'], fg=col).pack(pady=(4,0))
            var = tk.StringVar(value='0.00 m/s')
            setattr(self, vn+'_var', var)
            tk.Label(p, textvariable=var,
                     font=font.Font(family='Courier', size=12, weight='bold'),
                     bg=C['panel'], fg=col).pack()
            cv = tk.Canvas(p, width=230, height=12, bg=C['border'], highlightthickness=0)
            cv.pack(pady=(1,2))
            r = cv.create_rectangle(0,0,0,12, fill=col, outline='')
            setattr(self, cvn, cv)
            setattr(self, rn, r)

        # Indicators
        ind = tk.Frame(p, bg=C['panel'])
        ind.pack(fill='x', padx=6, pady=(6,0))

        tk.Label(ind, text='── AEB STATUS ──',
                 font=font.Font(family='Courier', size=9, weight='bold'),
                 bg=C['panel'], fg=C['v1']).grid(row=0, column=0, columnspan=4, sticky='w')

        aeb_inds = [
            ('aeb_warn',    'WARNING',   C['yellow']),
            ('aeb_partial', 'PARTIAL',   C['yellow']),
            ('aeb_hard',    'HARD BRK',  C['red']),
            ('aeb_stop',    'STOP',      C['red']),
        ]
        acc_inds = [
            ('acc_catch',  'CATCH UP',  C['cyan']),
            ('acc_follow', 'FOLLOW',    C['green']),
            ('acc_hard',   'HARD BRK',  C['red']),
            ('acc_stop',   'STOP',      C['red']),
        ]

        tk.Label(ind, text='── ACC STATUS ──',
                 font=font.Font(family='Courier', size=9, weight='bold'),
                 bg=C['panel'], fg=C['v2']).grid(row=2, column=0, columnspan=4, sticky='w', pady=(6,0))

        self._dots = {}
        for col, (key, label, color) in enumerate(aeb_inds):
            self._mki(ind, 1, col, key, label, color, SF)
        for col, (key, label, color) in enumerate(acc_inds):
            self._mki(ind, 3, col, key, label, color, SF)

        # Distances
        df = tk.Frame(p, bg=C['panel'])
        df.pack(fill='x', padx=6, pady=(8,4))
        for lbl, vn, col in [
            ('V1 dist:', '_v1d_var', C['v1']),
            ('V2 dist:', '_v2d_var', C['v2']),
        ]:
            tk.Label(df, text=lbl, font=SF, bg=C['panel'], fg=col).pack(side='left')
            var = tk.StringVar(value='∞')
            setattr(self, vn, var)
            tk.Label(df, textvariable=var, font=SF, bg=C['panel'],
                     fg=C['white']).pack(side='left', padx=(2,10))

    def _mki(self, parent, row, col, key, label, color, SF):
        f = tk.Frame(parent, bg=C['panel'])
        f.grid(row=row, column=col, padx=3, pady=1, sticky='w')
        dot = tk.Canvas(f, width=12, height=12, bg=C['panel'], highlightthickness=0)
        dot.pack(side='left')
        circle = dot.create_oval(1,1,11,11, fill=C['grey'], outline='')
        tk.Label(f, text=label, font=SF, bg=C['panel'], fg=C['white']).pack(side='left', padx=1)
        self._dots[key] = (dot, circle, color)

    # ── Mode / vehicle ────────────────────────────────────────────────────────

    def _set_mode(self, mode):
        self._mode = mode
        if mode == 'MANUAL':
            self._bmanu.configure(bg=C['green'], fg='black')
            self._bauto.configure( bg=C['grey'],  fg=C['white'])
            self.node.set_manual_mode(True)
            self._sv.set('Manual — select V1/V2/LEAD then use WASD or D-pad')
            for b in [self._bspawn, self._bstart_aeb, self._bstart_acc, self._bstop]:
                b.configure(state='disabled')
        else:
            self._bmanu.configure(bg=C['grey'],  fg=C['white'])
            self._bauto.configure( bg=C['cyan'],  fg='black')
            self.node.set_manual_mode(False)
            self._sv.set('Auto — Spawn → Start AEB / Start ACC')
            for b in [self._bspawn, self._bstart_aeb, self._bstart_acc, self._bstop]:
                b.configure(state='normal')
        self.node.send_manual('V1', 0.0, 0.0)
        self.node.send_manual('V2', 0.0, 0.0)
        self.node.send_manual('LV', 0.0, 0.0)

    def _set_vehicle(self, v):
        self._vehicle = v
        colors = {'V1': C['v1'], 'V2': C['v2'], 'LV': C['lv']}
        labels = {'V1': 'V1 (AEB)', 'V2': 'V2 (ACC)', 'LV': 'LEAD VEH'}
        for btn, key in [(self._bv1,'V1'), (self._bv2,'V2'), (self._blv,'LV')]:
            if key == v:
                btn.configure(bg=colors[key], fg='black')
            else:
                btn.configure(bg=C['grey'], fg=C['white'])
        self._msel_lbl.configure(text=labels[v], fg=colors[v])

    # ── Manual control ────────────────────────────────────────────────────────

    def _mcmd(self, lx, az):
        if self._mode == 'MANUAL':
            self.node.send_manual(self._vehicle, lx, az)

    def _kp(self, e):
        self._keys.add(e.keysym.lower()); self._hkeys()

    def _kr(self, e):
        self._keys.discard(e.keysym.lower()); self._hkeys()

    def _hkeys(self):
        if self._mode != 'MANUAL': return
        lx, az = 0.0, 0.0
        if 'w' in self._keys or 'up'    in self._keys: lx =  0.6
        if 's' in self._keys or 'down'  in self._keys: lx = -0.6
        if 'a' in self._keys or 'left'  in self._keys: az =  0.6
        if 'd' in self._keys or 'right' in self._keys: az = -0.6
        if 'space' in self._keys: lx, az = 0.0, 0.0
        self.node.send_manual(self._vehicle, lx, az)

    # ── Auto ─────────────────────────────────────────────────────────────────

    def _spawn_cars(self):
        self._sv.set('Resetting positions...')
        self.node.pub_stop()
        self.node.send_manual('V1', 0.0, 0.0)
        self.node.send_manual('V2', 0.0, 0.0)
        self.node.send_manual('LV', 0.0, 0.0)

        def do_reset():
            time.sleep(0.4)
            gz_set_pose('ego_aeb',      0.3, -1.25, 0.15)
            time.sleep(0.4)
            gz_set_pose('ego_acc',      0.3,  1.25, 0.15)
            time.sleep(0.4)
            gz_set_pose('lead_vehicle', 4.3,  1.25, 0.06)
            self.root.after(0, lambda: self._sv.set('Cars reset — ready to start'))
            self.root.after(0, lambda: self._bstart_aeb.configure(
                bg=C['v1'], fg='black', state='normal'))
            self.root.after(0, lambda: self._bstart_acc.configure(
                bg=C['v2'], fg='black', state='normal'))

        threading.Thread(target=do_reset, daemon=True).start()
        self._aeb_running = False
        self._acc_running = False

    def _start_aeb(self):
        if self._aeb_running: return
        self._aeb_running = True
        self.node.pub_start_aeb()
        self._bstart_aeb.configure(bg=C['grey'], state='disabled')
        self._sv.set('AEB running — auto-stop in 30s')
        self._aeb_timer = threading.Timer(30.0, lambda: self.root.after(0, self._done_aeb))
        self._aeb_timer.daemon = True; self._aeb_timer.start()

    def _start_acc(self):
        if self._acc_running: return
        self._acc_running = True
        self.node.pub_start_acc()
        self._bstart_acc.configure(bg=C['grey'], state='disabled')
        self._sv.set('ACC running — auto-stop in 30s')
        self._acc_timer = threading.Timer(30.0, lambda: self.root.after(0, self._done_acc))
        self._acc_timer.daemon = True; self._acc_timer.start()

    def _done_aeb(self):
        self._aeb_running = False
        self._bstart_aeb.configure(bg=C['v1'], fg='black', state='normal')
        self._sv.set('AEB done — press SPAWN to reset')

    def _done_acc(self):
        self._acc_running = False
        self._bstart_acc.configure(bg=C['v2'], fg='black', state='normal')
        self._sv.set('ACC done — press SPAWN to reset')

    def _stop_all(self):
        for t in [self._aeb_timer, self._acc_timer]:
            if t: t.cancel()
        self._aeb_running = False; self._acc_running = False
        self.node.pub_stop()
        for v in ['V1','V2','LV']:
            self.node.send_manual(v, 0.0, 0.0)
        self._bstart_aeb.configure(bg=C['v1'], fg='black', state='normal')
        self._bstart_acc.configure(bg=C['v2'], fg='black', state='normal')
        self._sv.set('STOPPED — press SPAWN to reset positions')

    # ── Update loop ───────────────────────────────────────────────────────────

    def _update(self):
        with GS.lock:
            v1s=GS.v1_speed; v2s=GS.v2_speed; lvs=GS.lv_speed
            v1d=GS.v1_dist;  v2d=GS.v2_dist
            aeb=GS.aeb_state; acc=GS.acc_state

        # Manual speed display for selected vehicle
        ms = {'V1': v1s, 'V2': v2s, 'LV': lvs}.get(self._vehicle, v1s)
        col_map = {'V1': C['v1'], 'V2': C['v2'], 'LV': C['lv']}
        self._mspd_var.set(f'{ms:.2f} m/s')
        bw = int(min(ms, 1.0) * 180)
        sc = C['red'] if ms > 0.8 else C['yellow'] if ms > 0.4 else C['green']
        self._mspd_cv.coords(self._mspd_r, 0,0,bw,14)
        self._mspd_cv.itemconfig(self._mspd_r, fill=sc)

        # Auto speed bars
        for spd, vn, rn, cvn in [
            (v1s, '_v1spd_var', '_v1r', '_v1cv'),
            (v2s, '_v2spd_var', '_v2r', '_v2cv'),
            (lvs, '_lvspd_var', '_lvr', '_lvcv'),
        ]:
            getattr(self, vn).set(f'{spd:.2f} m/s')
            bw2 = int(min(spd, 1.0) * 230)
            getattr(self, cvn).coords(getattr(self, rn), 0,0,bw2,12)

        # Distances
        self._v1d_var.set(f'{v1d:.2f}m' if v1d < 99 else '∞')
        self._v2d_var.set(f'{v2d:.2f}m' if v2d < 99 else '∞')

        # Indicators
        checks = {
            'aeb_warn':    'WARNING' in aeb,
            'aeb_partial': 'PARTIAL' in aeb,
            'aeb_hard':    'HARD'    in aeb,
            'aeb_stop':    'STOP'    in aeb,
            'acc_catch':   'CATCH'   in acc,
            'acc_follow':  'FOLLOW'  in acc,
            'acc_hard':    'HARD'    in acc,
            'acc_stop':    'STOP'    in acc,
        }
        for key, active in checks.items():
            dot, circle, color = self._dots[key]
            dot.itemconfig(circle, fill=color if active else C['grey'])

        self.root.after(100, self._update)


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
