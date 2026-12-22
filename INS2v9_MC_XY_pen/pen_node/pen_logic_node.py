#!/usr/bin/env python3
"""pen_logic_node.py -- DRAFT 2026-12-07, not yet run on the NUC. One file for Simulink INS2v8 AND INS2v9.

Decides pen up/down = "Simulink is in Line Tracking, from WP1 on" WITHOUT any Simulink change (rule H_T4 of
00_admin/pen_servo_study_20261204/REPORT.md), and publishes it for arduino_bridge_pen.py.

REQUIRED parameter sim_version (no default: the node refuses to start without it):
  v8  Simulink INS2v8 (Exp\\7): the stage moves on Start -> WP1, so the first Line episode of each run is NOT drawn
      (skip_lines 1). Identical to the 2026-12-07 draft.
  v9  Simulink INS2v9 (Exp\\8): Simulink keeps /stage/target_pos exactly at the centre on Start -> WP1 (xy_first_wp 2),
      so the pen is UP there by H_T4 alone and every Line episode is drawn (skip_lines 0); episode 1 = WP1 -> WP2.
  NEVER v9 with INS2v8 running: Start -> WP1 would be drawn. (v8 with INS2v9: WP1 -> WP2 not drawn, pen up.)
Line episodes are counted when the target leaves the exact centre; the counter resets when no /stage/target_pos
arrives for new_run_gap s (Simulink STOP).

Subscribes  /stage/target_pos  geometry_msgs/Point   (Simulink XY_PenCtrl, 20 Hz, only when xy_enable = 1)
            /motor_pwm         geometry_msgs/Point   (Simulink, 20 Hz; x = left PWM, y = right PWM, right inverted)
            /stage/stop        std_msgs/Empty        -> pen up until the target is back at the centre
Publishes   /pen/cmd           std_msgs/UInt8        0 = up, 1 = down; one message per /stage/target_pos message

Rule H_T4 (per /stage/target_pos message; REPORT.md section 8):
  down   when the target differs from the centre c (outside Line, Simulink publishes exactly c)
  up     (latched) when BOTH axes follow the Simulink return ramp (land exactly on c, or step toward c by
         >= 0.95 * xy_rate / 20 Hz) AND /motor_pwm is not "both tracks forward by more than 47 us"
  latch  released at c, or as soon as the target leaves the ramp pattern (hard correction inside Line);
         after /stage/stop only at c
Parameters MUST equal the Simulink setup_run.m values: xy_stage_c (centre_x, centre_y), xy_rate, publish 20 Hz.

NUC:  python3 pen_logic_node.py --ros-args -p sim_version:=v9 -p centre_x:=25.4 -p centre_y:=25.4 -p xy_rate:=30.0
Offline (no ROS):  python pen_logic_node.py --offline <run.csv> --sim v8|v9 [--c 25.4 25.4] [--rate 30]
"""
import math
import sys

SKIP_LINES = {'v8': 1, 'v9': 0}         # Line episodes not drawn at the start of each run, per Simulink version
FIRST_TARGET_WP = {'v8': 1, 'v9': 2}    # target WP index of Line episode 1 (for the log only)


class PenLogic:
    """H_T4 + skip of the first Line. No ROS inside, so the same code runs on the NUC and in the offline replay."""

    def __init__(self, cx=25.4, cy=25.4, rate=30.0, msg_dt=0.05, eps=1e-6, pwm_timeout=0.5, pwm_db=47.0,
                 skip_lines=1, new_run_gap=2.0):
        self.c = (cx, cy)
        self.pwm_db = pwm_db
        self.skip_lines = int(skip_lines)    # Line episodes NOT drawn at the start of each run (1 = start -> WP1)
        self.new_run_gap = new_run_gap       # s without /stage/target_pos = Simulink stopped -> new run
        self.n_line = 0                      # Line episodes seen in this run
        self.at_c = True                     # previous target exactly at the centre
        self.t_last = None
        self.started_mid_line = False
        self.dmax = rate * msg_dt          # mm per Simulink message at the rate limit
        self.eps = eps
        self.pwm_timeout = pwm_timeout
        self.prev = None                   # previous target (x, y)
        self.latch = False                 # pen held up (Line exit detected) until c, or until the ramp pattern breaks
        self.stop_hold = False             # latch set by /stage/stop: released only at c
        self.pwm = None                    # (t, L, R)

    def on_pwm(self, t, left, right):
        self.pwm = (t, left, right)

    def both_forward(self, t):
        if self.pwm is None or t - self.pwm[0] > self.pwm_timeout:
            return False
        _, left, right = self.pwm
        # both tracks forward by more than the ESC deadband compensation (47 = db_throttle / firmware ALLOC_DB);
        # inside +-47 us the track barely moves, so it does not count as "driving straight"
        return (left - 1500.0) > self.pwm_db and (1500.0 - right) > self.pwm_db

    def on_stop(self):
        self.latch = True
        self.stop_hold = True

    def _ramp_axis(self, new, old, c):
        """True if this axis moved like the Simulink return ramp to c: landed exactly on c, or stepped toward c
        by at least the rate limit (>= because a lost message gives a double step)."""
        if abs(new - c) <= self.eps:
            return True
        step = new - old
        return (step * (c - old) > 0) and abs(step) >= 0.95 * self.dmax and abs(new - c) < abs(old - c)

    def reset_run(self):
        self.n_line = 0
        self.at_c = True
        self.prev = None
        self.latch = False
        self.stop_hold = False
        self.started_mid_line = False

    def on_target(self, t, x, y):
        """Return 1 (down) or 0 (up) for this target message."""
        cx, cy = self.c
        if self.t_last is None or t - self.t_last > self.new_run_gap:
            self.reset_run()
            first = True
        else:
            first = False
        self.t_last = t
        off = math.hypot(x - cx, y - cy) > self.eps      # False for NaN -> up
        # Line episode counter: an episode starts when the target leaves the exact centre (Turning / Goto / Stop
        # always publish c, so consecutive Lines are separated). Node started in the middle of a Line -> that Line
        # is counted as the first one (v8: pen stays up, safe side; v9: drawn, an off-centre target is always a
        # Line from WP1 on).
        if off and (self.at_c or first):
            self.n_line += 1
            self.started_mid_line = first
        self.at_c = not off
        if not off:
            self.latch = False
        elif self.prev is not None:
            px, py = self.prev
            rx, ry = self._ramp_axis(x, px, cx), self._ramp_axis(y, py, cy)
            moved = abs(x - px) > self.eps or abs(y - py) > self.eps
            ramp = rx and ry and moved
            if not self.latch:
                # Line exit = both axes ramp to c AND the robot is not driving straight ahead
                if ramp and not self.both_forward(t):
                    self.latch = True
            elif self.stop_hold:
                pass                                     # after /stage/stop: up until the target is back at c
            elif not ramp:
                # the target left the ramp pattern -> this was a hard correction inside Line, not an exit
                self.latch = False
        self.prev = (x, y)
        if not self.latch:
            self.stop_hold = False
        return int(off and not self.latch and self.n_line > self.skip_lines)


def offline(argv):
    """Replay a Simulink run.csv (100 Hz log, every 5th sample = 20 Hz) and compare with mode_line."""
    import argparse, csv
    ap = argparse.ArgumentParser()
    ap.add_argument('--offline', required=True)
    ap.add_argument('--c', type=float, nargs=2, default=[25.4, 25.4])
    ap.add_argument('--rate', type=float, default=30.0)
    ap.add_argument('--sim', required=True, choices=sorted(SKIP_LINES))
    a = ap.parse_args(argv)
    lg = PenLogic(a.c[0], a.c[1], a.rate, skip_lines=SKIP_LINES[a.sim])
    with open(a.offline, newline='') as f:
        rd = csv.reader(f)
        h = next(rd)
        ix = {k: h.index(k) for k in ('time', 's_cmd_X', 's_cmd_Y', 'pwm_sent_left', 'pwm_sent_right',
                                      'mode_line', 'xy_enable', 'wp_idx')}
        n = agree = down_out = up_in = 0
        for i, r in enumerate(rd):
            if i % 5:
                continue
            v = {k: float(r[j]) for k, j in ix.items()}
            if v['xy_enable'] < 0.5:
                continue
            lg.on_pwm(v['time'], v['pwm_sent_left'], v['pwm_sent_right'])
            p = lg.on_target(v['time'], v['s_cmd_X'], v['s_cmd_Y'])
            line = int(v['mode_line'] > 0.5 and v['wp_idx'] >= 2)   # truth: Line from WP1 on (v8 and v9)
            n += 1; agree += (p == line); down_out += (p and not line); up_in += (line and not p)
    print(f'{a.offline}: {n} msgs, agree {100.0 * agree / max(1, n):.2f} %, '
          f'down outside Line {down_out * 0.05:.2f} s, up inside Line {up_in * 0.05:.2f} s')


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile
    from geometry_msgs.msg import Point
    from std_msgs.msg import Empty, UInt8

    class PenLogicNode(Node):
        def __init__(self):
            super().__init__('pen_logic')
            self.declare_parameter('centre_x', 25.4)    # = setup_run.m xy_stage_c(1)
            self.declare_parameter('centre_y', 25.4)    # = setup_run.m xy_stage_c(2)
            self.declare_parameter('xy_rate', 30.0)     # = setup_run.m xy_rate [mm/s]
            self.declare_parameter('sim_version', '')   # REQUIRED: 'v8' (Exp 7) or 'v9' (Exp 8)
            self.declare_parameter('new_run_gap', 2.0)  # s without /stage/target_pos -> new run (counter reset)
            g = lambda n: float(self.get_parameter(n).value)
            self.sim = str(self.get_parameter('sim_version').value).strip().lower()
            if self.sim not in SKIP_LINES:
                self.get_logger().error(
                    f"sim_version '{self.sim}' missing or invalid. Start with  -p sim_version:=v8  (Simulink INS2v8, "
                    f"Exp 7)  or  -p sim_version:=v9  (Simulink INS2v9, Exp 8). Node NOT started, pen stays UP.")
                raise SystemExit(2)
            self.lg = PenLogic(g('centre_x'), g('centre_y'), g('xy_rate'),
                               skip_lines=SKIP_LINES[self.sim], new_run_gap=g('new_run_gap'))
            self.pub = self.create_publisher(UInt8, '/pen/cmd', 10)
            q1 = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1)
            self.create_subscription(Point, '/stage/target_pos', self.on_target, q1)
            self.create_subscription(Point, '/motor_pwm', self.on_pwm, q1)
            self.create_subscription(Empty, '/stage/stop', lambda _m: self.lg.on_stop(), 10)
            self.last = None
            what = {'v8': 'Simulink INS2v8 (Exp 7): stage moves on Start -> WP1, Line episode 1 NOT drawn',
                    'v9': 'Simulink INS2v9 (Exp 8): stage idle on Start -> WP1, every Line episode drawn'}[self.sim]
            self.get_logger().info(f"pen_logic sim_version {self.sim} = {what}")
            self.get_logger().info(f"pen_logic: centre ({g('centre_x')}, {g('centre_y')}) mm, "
                                   f"xy_rate {g('xy_rate')} mm/s, skip_lines {self.lg.skip_lines}, "
                                   f"new_run_gap {g('new_run_gap')} s -> /pen/cmd")
            self.n_line_logged = 0

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_pwm(self, m):
            self.lg.on_pwm(self.now(), m.x, m.y)

        def on_target(self, m):
            p = self.lg.on_target(self.now(), m.x, m.y)
            self.pub.publish(UInt8(data=p))
            if self.lg.n_line != self.n_line_logged:
                self.n_line_logged = self.lg.n_line
                skip = self.lg.n_line <= self.lg.skip_lines
                if self.lg.started_mid_line:
                    leg = ' (node started / Wi-Fi back mid-Line)'
                else:
                    w = FIRST_TARGET_WP[self.sim] + self.lg.n_line - 1
                    leg = f" (expected {'Start' if w == 1 else 'WP%d' % (w - 1)} -> WP{w})"
                self.get_logger().info(f"Line episode {self.lg.n_line} started{leg}"
                                       f" -> {'NOT drawn (skip_lines)' if skip else 'drawn'}")
            if p != self.last:
                self.get_logger().info(f"pen {'DOWN' if p else 'UP'}  target ({m.x:.3f}, {m.y:.3f}) mm")
                self.last = p

    rclpy.init()
    try:
        node = PenLogicNode()
    except SystemExit:                       # sim_version missing: nothing was published, bridge timeout -> pen UP
        if rclpy.ok():
            rclpy.shutdown()
        raise
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.pub.publish(UInt8(data=0))
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    if '--offline' in sys.argv:
        offline(sys.argv[1:])
    else:
        main()
