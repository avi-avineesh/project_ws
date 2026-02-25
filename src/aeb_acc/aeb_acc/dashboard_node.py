#!/usr/bin/env python3
import rclpy, math, curses, threading, time
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import String

class DS:
    ego_speed=0.0; lead_speed=0.0; distance=float('inf')
    state='IDLE'; mode='aeb'; history=[]; max_speed=1.0
    lock=threading.Lock()

class DashboardNode(Node):
    def __init__(self):
        super().__init__('dashboard_node')
        self.create_subscription(Odometry,  '/odom',              self._ego,   10)
        self.create_subscription(Odometry,  '/lead_vehicle/odom', self._lead,  10)
        self.create_subscription(LaserScan, '/gz/lidar_range',    self._lidar, 10)
        self.create_subscription(String,    '/aeb_state',         self._state, 10)
    def _ego(self,msg):
        with DS.lock: DS.ego_speed=abs(msg.twist.twist.linear.x)
    def _lead(self,msg):
        with DS.lock: DS.lead_speed=abs(msg.twist.twist.linear.x)
    def _lidar(self,msg):
        r=[x for x in msg.ranges if math.isfinite(x) and msg.range_min<x<msg.range_max]
        with DS.lock: DS.distance=min(r) if r else float('inf')
    def _state(self,msg):
        parts=msg.data.split('|')
        if len(parts)>=5:
            ns=parts[0]
            with DS.lock:
                try: DS.distance=float(parts[1])
                except: pass
                DS.mode=parts[4]
                if ns!=DS.state:
                    DS.history.append(f'{DS.state} -> {ns}')
                    DS.history=DS.history[-6:]
                DS.state=ns

def speed_bar(s,mx,w=28):
    f=int((min(s,mx)/max(mx,0.001))*w)
    return '█'*f+'░'*(w-f)

def draw(stdscr):
    curses.curs_set(0); curses.start_color(); curses.use_default_colors()
    curses.init_pair(1,curses.COLOR_GREEN,-1)
    curses.init_pair(2,curses.COLOR_YELLOW,-1)
    curses.init_pair(3,curses.COLOR_RED,-1)
    curses.init_pair(4,curses.COLOR_CYAN,-1)
    curses.init_pair(5,curses.COLOR_WHITE,-1)
    curses.init_pair(6,curses.COLOR_BLACK,curses.COLOR_RED)
    curses.init_pair(7,curses.COLOR_BLACK,curses.COLOR_GREEN)
    curses.init_pair(8,curses.COLOR_BLACK,curses.COLOR_YELLOW)
    stdscr.nodelay(True)
    while True:
        with DS.lock:
            ego=DS.ego_speed; lead=DS.lead_speed; dist=DS.distance
            state=DS.state; mode=DS.mode.upper(); hist=list(DS.history)
        stdscr.erase(); h,w=stdscr.getmaxyx()
        title=f'  ADAS DASHBOARD  |  MODE: {mode}  '
        stdscr.addstr(0,0,title.ljust(w)[:w],curses.color_pair(5)|curses.A_BOLD)
        sc=(curses.color_pair(6)|curses.A_BOLD if 'STOP' in state else
            curses.color_pair(3)|curses.A_BOLD if 'HARD' in state else
            curses.color_pair(8)|curses.A_BOLD if 'PARTIAL' in state else
            curses.color_pair(2) if 'WARNING' in state or 'APPROACH' in state else
            curses.color_pair(4) if 'FOLLOW' in state or 'ACC' in state else
            curses.color_pair(1))
        stdscr.addstr(2,2,'STATE: ',curses.color_pair(5))
        stdscr.addstr(2,9,f'● {state:<24}',sc)
        stdscr.addstr(4,2,'─── SPEEDS ──────────────────────────────',curses.color_pair(5))
        ep=ego/DS.max_speed*100
        stdscr.addstr(5,2,f'EGO  {ego:5.2f} m/s │',curses.color_pair(5))
        stdscr.addstr(5,17,speed_bar(ego,DS.max_speed),curses.color_pair(3) if ep>80 else curses.color_pair(1))
        stdscr.addstr(5,46,f'│{ep:5.1f}%',curses.color_pair(5))
        if mode=='ACC':
            lp=lead/DS.max_speed*100
            stdscr.addstr(6,2,f'LEAD {lead:5.2f} m/s │',curses.color_pair(5))
            stdscr.addstr(6,17,speed_bar(lead,DS.max_speed),curses.color_pair(4))
            stdscr.addstr(6,46,f'│{lp:5.1f}%',curses.color_pair(5))
        stdscr.addstr(8,2,'─── DISTANCE ────────────────────────────',curses.color_pair(5))
        ds=f'{dist:.3f} m' if dist<99 else '∞  (clear)'
        dc=(curses.color_pair(3)|curses.A_BOLD if dist<0.40 else
            curses.color_pair(2) if dist<1.00 else curses.color_pair(1))
        stdscr.addstr(9,2,f'Distance:  {ds}',dc)
        stdscr.addstr(11,2,'─── INDICATORS ──────────────────────────',curses.color_pair(5))
        inds=[
            ('ACC CATCH UP', 'CATCH_UP' in state, curses.color_pair(4)),
            ('ACC FOLLOW',   'FOLLOW'   in state, curses.color_pair(7)),
            ('AEB WARNING',  'WARNING'  in state, curses.color_pair(2)),
            ('PARTIAL BRAKE','PARTIAL'  in state, curses.color_pair(8)|curses.A_BOLD),
            ('HARD BRAKE',   'HARD'     in state, curses.color_pair(3)|curses.A_BOLD),
            ('FULL STOP',    'STOP'     in state, curses.color_pair(6)|curses.A_BOLD),
        ]
        for i,(label,active,color) in enumerate(inds):
            col=2 if i<3 else 26; row=12+(i%3)
            try: stdscr.addstr(row,col,f'[{"●" if active else "○"}] {label:<15}',color if active else curses.color_pair(5))
            except curses.error: pass
        stdscr.addstr(16,2,'─── HISTORY ─────────────────────────────',curses.color_pair(5))
        for i,e in enumerate(hist[-5:]):
            try: stdscr.addstr(17+i,4,e[:w-6],curses.color_pair(4))
            except curses.error: pass
        try: stdscr.addstr(h-1,0,"  q=quit  |  trigger: ros2 topic pub --once /start std_msgs/msg/String \"{data: 'start'}\"  "[:w-1],curses.color_pair(5))
        except curses.error: pass
        stdscr.refresh()
        if stdscr.getch()==ord('q'): break
        time.sleep(0.1)

def main(args=None):
    rclpy.init(args=args)
    node=DashboardNode()
    threading.Thread(target=rclpy.spin,args=(node,),daemon=True).start()
    try: curses.wrapper(draw)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()

if __name__=='__main__': main()
