#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
zk_diag.py — Zigzag diagnosis: ZeroKey error or communication error?

Runs on the NUC (alongside the 3 terminals: Xsens, arduino_bridge.py, zerokey bridge).

  # 1) Passive logging (drive with RC manual, or while Simulink runs auto)
  python3 zk_diag.py record --tag fw_new_rc --insmode 2 --fw <version> --note "after FW update"
  python3 zk_diag.py record --tag static
  python3 zk_diag.py record --tag rc_straight
  python3 zk_diag.py record --tag auto_run

  # 2) Keyboard driving via /motor_pwm (CH5 = AUTO, Simulink must be OFF)
  #    -> same path NUC -> serial -> Arduino as auto mode, but open-loop
  python3 zk_diag.py record --tag pc_100hz --teleop --rate 100   # historical; use --rate 20 until phase 3d
  python3 zk_diag.py record --tag pc_20hz  --teleop --rate 20

  # 3) Analysis (also runs on a PC without ROS; needs only numpy + matplotlib)
  python3 zk_diag.py analyze ~/tbh_mc/logs/zk_logs/20261105_143000_rc_straight
  python3 zk_diag.py analyze <dir> --t0 5 --t1 25      # analyze only the straight segment 5..25 s
  python3 zk_diag.py analyze <dir_old> <dir_new> --no-basic   # compare sawtooth before/after firmware

Teleop keys:  w/s = V +/-   a/d = W +/- (a = turn left/CCW)   x = W=0
              space = stop (V=W=0)   t = steering step test (doublet)   q = quit (sends 1500,1500)
SAFETY: the Arduino keeps the last PWM if commands stop. Always keep a hand on the CH6 kill switch.
"""
import argparse
import csv
import datetime as _dt
import math
import os
import sys
import threading
import time

# ---------------------------------------------------------------------------
# Control allocation — exact copy of allocate() in mc_motor_controller.ino
# (defaults = values currently in the Arduino; override via CLI to match Simulink calc_pwm_v2)
# ---------------------------------------------------------------------------
def constrain(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def allocate(V, W, P=400.0, db=47.0, eps=20.0, turncap=1.0,
             throttle_sign=1.0, steer_sign=1.0, neutral=1500):
    db = constrain(db, 0.0, 200.0)
    Pe = P - db
    v = constrain(V / 0.5, -1.0, 1.0)
    w = constrain(W / 0.5, -1.0, 1.0)
    T = throttle_sign * v * Pe
    S = steer_sign * w * Pe
    S = constrain(S, -turncap * Pe, turncap * Pe)
    Tlim = Pe - abs(S)
    T = constrain(T, -Tlim, Tlim)
    L = T - S
    R = T + S
    L += db * constrain(L / eps, -1.0, 1.0)
    R += db * constrain(R / eps, -1.0, 1.0)
    left = int(constrain(int(neutral + L), 1100, 1900))
    right = int(constrain(int(neutral - R), 1100, 1900))   # right motor is mounted mirrored
    return left, right


def pwm_to_TS(L, R):
    """Back-calculate (approximately, ignoring deadband compensation) throttle T and steering S [count] from PWM.
    L = 1500 + (T - S), R = 1500 - (T + S)."""
    T = (L - R) / 2.0
    S = (3000.0 - L - R) / 2.0
    return T, S


# ---------------------------------------------------------------------------
# RECORD
# ---------------------------------------------------------------------------
def run_record(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
    from rclpy.executors import SingleThreadedExecutor
    from geometry_msgs.msg import PointStamped, QuaternionStamped, TwistStamped, Point
    from std_msgs.msg import String, Int32
    from sensor_msgs.msg import Imu

    stamp = time.strftime('%Y%m%d_%H%M%S')
    outdir = os.path.expanduser(os.path.join(args.outroot, f'{stamp}_{args.tag}'))
    os.makedirs(outdir, exist_ok=True)

    alloc_kw = dict(P=args.P, db=args.db, eps=args.eps, turncap=args.turncap,
                    throttle_sign=args.throttle_sign, steer_sign=args.steer_sign)

    with open(os.path.join(outdir, 'meta.txt'), 'w') as f:
        f.write(f'insmode={args.insmode}\nfirmware={args.fw}\nnote={args.note}\n')
        f.write(f'tag={args.tag}\nstart_wall={time.time():.6f}\nteleop={args.teleop}\n'
                f'rate={args.rate}\nalloc={alloc_kw}\nargv={" ".join(sys.argv)}\n')

    rel = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)

    class Recorder(Node):
        def __init__(self):
            super().__init__('zk_diag_recorder')
            self.files = {}
            self.counts = {}
            self._open('zk_pos', ['t_recv', 't_hdr', 'x', 'y', 'z'])
            self._open('zk_vel', ['t_recv', 't_hdr', 'vx', 'vy', 'vz'])
            self._open('zk_ori', ['t_recv', 't_hdr', 'qw', 'qx', 'qy', 'qz'])
            self._open('zk_seq', ['t_recv', 'seq'])
            self._open('zk_insseq', ['t_recv', 'ins_seq'])
            self._open('zk_ts', ['t_recv', 'ts_raw'])
            self._open('zk_state', ['t_recv', 'kind', 'value'])
            self._open('imu', ['t_recv', 't_hdr', 'qw', 'qx', 'qy', 'qz', 'gx', 'gy', 'gz', 'ax', 'ay', 'az'])
            self._open('pwm', ['t_recv', 'L', 'R'])
            if args.teleop:
                self._open('cmd', ['t_pub', 'V', 'W', 'L', 'R'])

            def hdr(m):
                return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

            self.create_subscription(PointStamped, '/zerokey/position',
                lambda m: self._w('zk_pos', [time.time(), hdr(m), m.point.x, m.point.y, m.point.z]), rel)
            self.create_subscription(TwistStamped, '/zerokey/vel',
                lambda m: self._w('zk_vel', [time.time(), hdr(m), m.twist.linear.x, m.twist.linear.y, m.twist.linear.z]), rel)
            self.create_subscription(QuaternionStamped, '/zerokey/orientation',
                lambda m: self._w('zk_ori', [time.time(), hdr(m), m.quaternion.w, m.quaternion.x, m.quaternion.y, m.quaternion.z]), rel)
            self.create_subscription(Int32, '/zerokey/seq', lambda m: self._w('zk_seq', [time.time(), m.data]), rel)
            self.create_subscription(Int32, '/zerokey/ins_seq', lambda m: self._w('zk_insseq', [time.time(), m.data]), rel)
            self.create_subscription(String, '/zerokey/timestamp', lambda m: self._w('zk_ts', [time.time(), m.data]), rel)
            for k in ('ins_state', 'us_state', 'flag'):
                self.create_subscription(Int32, f'/zerokey/{k}',
                    lambda m, k=k: self._w('zk_state', [time.time(), k, m.data]), rel)
            self.create_subscription(Imu, '/imu/data',
                lambda m: self._w('imu', [time.time(), hdr(m),
                    m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z,
                    m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
                    m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]),
                qos_profile_sensor_data)
            # /motor_pwm: whether from Simulink (auto) or from this script (teleop)
            self.create_subscription(Point, '/motor_pwm',
                lambda m: self._w('pwm', [time.time(), m.x, m.y]), rel)

            self.create_timer(1.0, self._flush)

            # --- teleop state ---
            self.V = 0.0
            self.W = 0.0
            self.doublet_t0 = None
            self.pub = None

        def _open(self, name, header):
            f = open(os.path.join(outdir, name + '.csv'), 'w', newline='')
            w = csv.writer(f)
            w.writerow(header)
            self.files[name] = (f, w)
            self.counts[name] = 0

        def _w(self, name, row):
            self.files[name][1].writerow(row)
            self.counts[name] += 1

        def _flush(self):
            for f, _ in self.files.values():
                f.flush()

        # ---- teleop ----
        def start_teleop(self):
            n_other = self.count_publishers('/motor_pwm')
            if n_other > 0:
                self.get_logger().error(
                    f'/motor_pwm already has {n_other} other publisher(s) (Simulink running?). Stop it before teleop.')
                return False
            self.pub = self.create_publisher(Point, '/motor_pwm', rel)
            self.create_timer(1.0 / args.rate, self._teleop_tick)
            return True

        def current_W(self):
            if self.doublet_t0 is not None:
                t = time.time() - self.doublet_t0
                if t < 1.0:
                    return args.doublet_w
                if t < 2.0:
                    return -args.doublet_w
                self.doublet_t0 = None
                self.W = 0.0
            return self.W

        def _teleop_tick(self):
            W = self.current_W()
            L, R = allocate(self.V, W, **alloc_kw)
            self.send(L, R, self.V, W)

        def send(self, L, R, V=0.0, W=0.0):
            m = Point()
            m.x, m.y, m.z = float(L), float(R), 0.0
            self.pub.publish(m)
            self._w('cmd', [time.time(), V, W, L, R])

        def close(self):
            self._flush()
            for f, _ in self.files.values():
                f.close()

    rclpy.init()
    node = Recorder()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    print(f'📁 Log: {outdir}')
    teleop_ok = False
    if args.teleop:
        print('⏳ Waiting 2 s for DDS discovery, then checking /motor_pwm ...')
        time.sleep(2.0)
        teleop_ok = node.start_teleop()
        if not teleop_ok:
            args.teleop = False

    try:
        if teleop_ok:
            teleop_loop(node, args)
        else:
            print('⏺  Recording (Ctrl+C to stop) ...')
            while True:
                time.sleep(2.0)
                c = node.counts
                print(f"\r zk_pos={c['zk_pos']:6d}  imu={c['imu']:7d}  pwm={c['pwm']:7d}  "
                      f"seq={c['zk_seq']:6d}", end='', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if teleop_ok:
            node.V, node.W, node.doublet_t0 = 0.0, 0.0, None
            for _ in range(30):                    # send neutral several times to be sure
                node.send(1500, 1500)
                time.sleep(0.01)
        time.sleep(0.2)
        try:
            ex.shutdown(timeout_sec=1.0)
            th.join(timeout=2.0)
            node.close()
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
        print(f'\n✅ Saved: {outdir}\n   Analyze: python3 {sys.argv[0]} analyze {outdir}')


def teleop_loop(node, args):
    import termios
    import tty
    import select
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    print('⌨  Teleop: w/s V±, a/d W±, x W=0, space stop, t doublet, q quit.  CH5 must be AUTO.')
    try:
        tty.setcbreak(fd)
        while True:
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if r:
                ch = sys.stdin.read(1)
                if ch == 'q':
                    break
                elif ch == 'w':
                    node.V = min(node.V + args.dv, args.vmax)
                elif ch == 's':
                    node.V = max(node.V - args.dv, -args.vmax)
                elif ch == 'a':
                    node.W = min(node.W + args.dw, 0.5)
                elif ch == 'd':
                    node.W = max(node.W - args.dw, -0.5)
                elif ch == 'x':
                    node.W = 0.0
                elif ch == ' ':
                    node.V, node.W, node.doublet_t0 = 0.0, 0.0, None
                elif ch == 't':
                    node.doublet_t0 = time.time()
            W = node.current_W()
            L, R = allocate(node.V, W, P=args.P, db=args.db, eps=args.eps, turncap=args.turncap,
                            throttle_sign=args.throttle_sign, steer_sign=args.steer_sign)
            print(f'\r V={node.V:+.2f}  W={W:+.2f}  ->  L={L} R={R}   zk={node.counts["zk_pos"]:5d} '
                  f'imu={node.counts["imu"]:6d}   ', end='', flush=True)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


# ---------------------------------------------------------------------------
# ANALYZE (needs only numpy; matplotlib optional)
# ---------------------------------------------------------------------------
def load_csv(path, str_cols=()):
    import numpy as np
    if not os.path.exists(path):
        return None
    with open(path, newline='') as f:
        rd = csv.reader(f)
        header = next(rd, None)
        if header is None:
            return None
        rows = [r for r in rd if len(r) == len(header)]
    if not rows:
        return None
    out = {}
    for i, h in enumerate(header):
        col = [r[i] for r in rows]
        if h in str_cols:
            out[h] = np.array(col, dtype=object)
        else:
            out[h] = np.array([float(c) if c not in ('', 'nan') else np.nan for c in col])
    return out


def parse_zk_time(s):
    """ZeroKey Timestamp -> epoch seconds (format not certain: try number, then ISO-8601)."""
    s = str(s).strip()
    if not s:
        return math.nan
    try:
        v = float(s)
        if v > 1e14:
            return v * 1e-6      # µs
        if v > 1e11:
            return v * 1e-3      # ms
        return v
    except ValueError:
        pass
    try:
        t = s.replace('Z', '+00:00')
        if '.' in t:             # truncate fractional part to 6 digits
            head, rest = t.split('.', 1)
            frac = ''.join(ch for ch in rest if ch.isdigit())
            tz = rest[len(frac):]
            t = f'{head}.{frac[:6]}{tz}'
        d = _dt.datetime.fromisoformat(t)
        if d.tzinfo is None:
            d = d.replace(tzinfo=_dt.timezone.utc)
        return d.timestamp()
    except Exception:
        return math.nan


def dt_stats(t):
    import numpy as np
    d = np.diff(t) * 1000.0
    if d.size == 0:
        return None
    return dict(n=t.size, rate=(t.size - 1) / (t[-1] - t[0]) if t[-1] > t[0] else 0,
                med=np.median(d), p95=np.percentile(d, 95), p99=np.percentile(d, 99), max=d.max(), d=d)


def pair_forward(t_ref, t_other, tol=0.02):
    """For each t_ref, index of the first t_other sample >= t_ref (within tol seconds), or -1."""
    import numpy as np
    idx = np.searchsorted(t_other, t_ref - 1e-4)
    ok = (idx < t_other.size)
    idx2 = np.where(ok, idx, 0)
    ok &= np.abs(t_other[idx2] - t_ref) < tol
    return np.where(ok, idx2, -1)


def longest_true_run(mask):
    import numpy as np
    best, cur, bs, s = 0, 0, 0, 0
    for i, m in enumerate(mask):
        if m:
            if cur == 0:
                s = i
            cur += 1
            if cur > best:
                best, bs = cur, s
        else:
            cur = 0
    return (bs, bs + best) if best > 0 else (0, 0)


def detrend(t, y):
    import numpy as np
    A = np.vstack([t - t.mean(), np.ones_like(t)]).T
    c, *_ = np.linalg.lstsq(A, y, rcond=None)
    return y - A @ c


def dominant_period(t, y, fs=20.0):
    import numpy as np
    if t.size < 20:
        return math.nan
    tg = np.arange(t[0], t[-1], 1.0 / fs)
    yg = np.interp(tg, t, y)
    yg = yg - yg.mean()
    Y = np.abs(np.fft.rfft(yg * np.hanning(yg.size)))
    f = np.fft.rfftfreq(yg.size, 1.0 / fs)
    m = (f > 0.05) & (f < 5.0)
    if not m.any():
        return math.nan
    return 1.0 / f[m][np.argmax(Y[m])]


def xcorr_lag(t_u, u, t_y, y, fs=100.0, maxlag=1.0):
    """Delay (s) from u -> y at the peak of |cross-correlation| with lag >= 0."""
    import numpy as np
    t0, t1 = max(t_u[0], t_y[0]), min(t_u[-1], t_y[-1])
    if t1 - t0 < 3.0:
        return math.nan, math.nan
    tg = np.arange(t0, t1, 1.0 / fs)
    ug = np.interp(tg, t_u, u)
    yg = np.interp(tg, t_y, y)
    ug = ug - ug.mean()
    yg = yg - yg.mean()
    if ug.std() < 1e-9 or yg.std() < 1e-9:
        return math.nan, math.nan
    ug /= ug.std()
    yg /= yg.std()
    n = ug.size
    best_l, best_c = 0, 0.0
    for l in range(0, int(maxlag * fs)):
        c = np.dot(ug[:n - l], yg[l:]) / (n - l)
        if abs(c) > abs(best_c):
            best_l, best_c = l, c
    return best_l / fs, best_c


def run_analyze(args):
    import numpy as np
    d = os.path.expanduser(args.dir)
    pos = load_csv(os.path.join(d, 'zk_pos.csv'))
    vel = load_csv(os.path.join(d, 'zk_vel.csv'))
    seq = load_csv(os.path.join(d, 'zk_seq.csv'))
    ts = load_csv(os.path.join(d, 'zk_ts.csv'), str_cols=('ts_raw',))
    st = load_csv(os.path.join(d, 'zk_state.csv'), str_cols=('kind',))
    imu = load_csv(os.path.join(d, 'imu.csv'))
    pwm = load_csv(os.path.join(d, 'pwm.csv'))
    cmd = load_csv(os.path.join(d, 'cmd.csv'))

    rep = []
    P = lambda s='': rep.append(s)
    flags = {}
    P(f'=== zk_diag report: {d} ===')
    if pos is None or pos['t_recv'].size < 10:
        print('Not enough /zerokey/position data.')
        return
    T0 = pos['t_recv'][0]

    # ---- 1. ZeroKey stream timing ----
    P('\n[1] ZeroKey stream to the NUC (SignalR -> bridge -> ROS)')
    s = dt_stats(pos['t_recv'])
    P(f"  samples={s['n']}  rate={s['rate']:.1f} Hz  dt median={s['med']:.1f} ms  p95={s['p95']:.1f}  "
      f"p99={s['p99']:.1f}  max={s['max']:.0f} ms")
    gaps = int((s['d'] > 100).sum())
    P(f'  gaps >100 ms: {gaps}   (>250 ms: {int((s["d"] > 250).sum())})')
    flags['zk_gaps'] = False
    if ts is not None and ts['t_recv'].size == pos['t_recv'].size:
        tz_ = np.array([parse_zk_time(x) for x in ts['ts_raw']])
        if np.isfinite(tz_).sum() > 10:
            g_ecd = np.diff(tz_) > 0.08
            g_rx = np.diff(ts['t_recv']) > 0.08
            P(f'  of {int(g_rx.sum())} gaps >80 ms at the NUC: {int((g_rx & g_ecd).sum())} gaps already in the ECD Timestamp '
              f'(ECD output no sample), {int((g_rx & ~g_ecd).sum())} gaps from the transport')
            flags['zk_gaps'] = (g_rx & ~g_ecd).sum() > 0.01 * s['n']
    if seq is not None and seq['seq'].size > 2:
        # ZeroKey: Sequence = 10 Hz ultrasonic frame, 2 INS samples per frame (InsSequence 0/1) -> each seq appearing twice is NORMAL
        us_ = np.unique(seq['seq'].astype(np.int64))
        ds = np.diff(us_)
        lost = int(ds[(ds > 1) & (ds < 1000)].sum() - ((ds > 1) & (ds < 1000)).sum())
        P(f'  Sequence (10 Hz frames, 2 INS samples each): lost ≈{lost} frames '
          f'({100 * lost / max(1, us_.size + lost):.1f}%)')
        flags['zk_lost'] = lost > 0.02 * us_.size
    if st is not None:
        for k, good in (('us_state', lambda v: v == 3), ('ins_state', lambda v: v >= 4)):
            m = st['kind'] == k
            if m.any():
                v = st['value'][m]
                P(f'  {k}: good {100 * np.mean(good(v)):.1f}%  (values seen: {sorted(set(int(q) for q in v))})')
                if k == 'us_state':
                    flags['us_bad'] = np.mean(good(v)) < 0.95

    # ---- 2. Latency jitter ECD -> NUC ----
    P('\n[2] ECD -> NUC latency jitter (offset = t_received - ZeroKey Timestamp, drift removed)')
    if ts is not None and ts['t_recv'].size > 20:
        tz = np.array([parse_zk_time(x) for x in ts['ts_raw']])
        ok = np.isfinite(tz)
        if ok.sum() > 20:
            off = ts['t_recv'][ok] - tz[ok]
            r = detrend(ts['t_recv'][ok], off) * 1000
            r -= np.median(r)
            P(f'  std={r.std():.1f} ms  p5..p95={np.percentile(r, 5):.1f}..{np.percentile(r, 95):.1f} ms  '
              f'max extra delay={r.max():.0f} ms  (absolute offset is meaningless: two different clocks)')
            flags['zk_jitter'] = (np.percentile(r, 95) - np.percentile(r, 5)) > 60
            jit = (ts['t_recv'][ok] - T0, r)
        else:
            P(f'  Cannot parse Timestamp (example: {ts["ts_raw"][0]!r}) -> skipped.')
            jit = None
    else:
        jit = None
        P('  No /zerokey/timestamp.')

    # ---- 3. Position jumps ----
    # Wall plane: horizontal = world x, vertical = world z, normal = world y
    t = pos['t_recv']
    X, Z, Yn = pos['x'], pos['z'], pos['y']
    dtp = np.diff(t)
    step = np.hypot(np.diff(X), np.diff(Z))
    spd = step / np.maximum(dtp, 1e-3)
    P('\n[3] ZeroKey position jumps (in the x-z wall plane)')
    # outlier = deviation from the 7-sample moving median > --jump-m
    k7 = 3
    if X.size > 2 * k7 + 1:
        from numpy.lib.stride_tricks import sliding_window_view as swv
        mx = np.median(swv(np.pad(X, k7, mode='edge'), 2 * k7 + 1), axis=1)
        mz = np.median(swv(np.pad(Z, k7, mode='edge'), 2 * k7 + 1), axis=1)
        dev = np.hypot(X - mx, Z - mz)
    else:
        dev = np.zeros_like(X)
    nj = int((dev > args.jump_m).sum())
    P(f'  outlier >{1000 * args.jump_m:.0f} mm from the local median: {nj} samples; largest deviation {1000 * dev.max():.1f} mm; '
      f'max instantaneous speed {spd.max():.2f} m/s;\n  '
      f'normal y: std {1000 * np.nanstd(Yn):.1f} mm (should be nearly constant)')
    flags['zk_jumps'] = nj > 0

    # ---- 4. Choose the straight-segment analysis window ----
    tr = t - T0
    if args.t0 is not None or args.t1 is not None:
        w0 = args.t0 if args.t0 is not None else 0
        w1 = args.t1 if args.t1 is not None else tr[-1]
        win_src = 'parameters --t0/--t1'
    elif cmd is not None and cmd['t_pub'].size > 10:
        straight = (np.abs(cmd['W']) < 1e-6) & (np.abs(cmd['V']) > 1e-6)
        a, b = longest_true_run(straight)
        w0, w1 = cmd['t_pub'][a] - T0, cmd['t_pub'][max(a, b - 1)] - T0
        if w1 - w0 > 3.0:
            w0 += 1.0                                                            # skip 1 s of acceleration
        win_src = 'teleop: longest segment with V≠0, W=0'
    else:
        if vel is not None and vel['t_recv'].size > 10:
            vs = np.interp(t, vel['t_recv'], np.hypot(vel['vx'], vel['vz']))
        else:
            vs = np.r_[spd[0], spd]
        k = max(1, int(round(s['rate'] * 0.5)))
        vs = np.convolve(vs, np.ones(k) / k, mode='same')
        a, b = longest_true_run(vs > args.vmove)
        w0, w1 = tr[a], tr[max(a, b - 1)]
        win_src = f'auto: longest moving segment (v>{args.vmove} m/s) — if it includes turns, set --t0/--t1'
    P(f'\n[4] Straight segment analyzed: {w0:.1f} .. {w1:.1f} s  ({win_src})')
    m = (tr >= w0) & (tr <= w1)
    res = {}
    if m.sum() < 20:
        P('  Segment too short — skipping parts 4/5.')
    else:
        tw, xw, zw = t[m], X[m], Z[m]
        pts = np.vstack([xw - xw.mean(), zw - zw.mean()])
        U, S_, Vt = np.linalg.svd(pts, full_matrices=False)
        dirv = U[:, 0]
        along = dirv @ pts
        if along[-1] < along[0]:
            dirv, along = -dirv, -along
        nrm = np.array([-dirv[1], dirv[0]])
        e_zk = nrm @ pts                                     # cross-track relative to the fitted line
        e_zk = detrend(tw, e_zk)
        L_seg = along[-1] - along[0]
        v_mean = L_seg / (tw[-1] - tw[0])
        P(f'  distance {L_seg:.2f} m, mean speed {v_mean:.3f} m/s, line direction '
          f'{math.degrees(math.atan2(dirv[1], dirv[0])):.1f}° (from x axis)')
        P(f'  ZeroKey cross-track: std={1000 * e_zk.std():.1f} mm, peak-peak={1000 * np.ptp(e_zk):.1f} mm, '
          f'dominant period ≈{dominant_period(tw, e_zk):.2f} s')
        res.update(tw=tw - T0, e_zk=e_zk)

        # ZeroKey course angle (from INS velocity if available)
        if vel is not None and vel['t_recv'].size > 20:
            mv = (vel['t_recv'] - T0 >= w0) & (vel['t_recv'] - T0 <= w1)
            tv = vel['t_recv'][mv]
            vel2 = np.vstack([vel['vx'][mv], vel['vz'][mv]])
            th_zk = np.arctan2(nrm @ vel2, dirv @ vel2)
        else:
            tv = tw[1:]
            th_zk = np.arctan2(np.diff(e_zk), np.diff(along))
        th_zk = np.unwrap(th_zk)

        # IMU: integrate yaw-axis gyro -> relative heading
        if imu is not None and imu['t_recv'].size > 100:
            ax = args.yaw_axis
            gstd = {k: np.nanstd(imu['g' + k]) for k in 'xyz'}
            if ax == 'auto':
                ax = max(gstd, key=gstd.get)
            P(f'  IMU gyro std over whole log: x={gstd["x"]:.3f} y={gstd["y"]:.3f} z={gstd["z"]:.3f} rad/s -> using axis {ax}')
            mi = (imu['t_recv'] - T0 >= w0) & (imu['t_recv'] - T0 <= w1)
            ti = imu['t_hdr'][mi] if np.all(np.isfinite(imu['t_hdr'][mi])) and np.ptp(imu['t_hdr'][mi]) > 0 else imu['t_recv'][mi]
            ti = ti - ti[0] + imu['t_recv'][mi][0]
            g = imu['g' + ax][mi]
            psi = np.concatenate([[0], np.cumsum(0.5 * (g[1:] + g[:-1]) * np.diff(ti))])
            psi = detrend(ti, psi)                       # remove gyro bias + initial heading offset
            # lateral offset from real rotation: e_imu = ∫ v sin(psi) dt
            best = None
            for sg in (+1, -1):
                e_imu = np.concatenate([[0], np.cumsum(v_mean * np.sin(sg * psi[1:]) * np.diff(ti))])
                e_imu = detrend(ti, e_imu)
                ei = np.interp(tw, ti, e_imu)
                c = np.corrcoef(ei, e_zk)[0, 1] if ei.std() > 0 else 0
                if best is None or c > best[0]:
                    best = (c, sg, e_imu, ei)
            c_e, sg, e_imu, ei = best
            psi_i = np.interp(tv, ti, sg * psi)
            thd = detrend(tv, th_zk)
            c_h = np.corrcoef(psi_i, thd)[0, 1] if psi_i.std() > 0 and thd.std() > 0 else math.nan
            ratio = e_zk.std() / max(ei.std(), 1e-6)
            noise = (e_zk - ei).std()          # part of ZeroKey not explained by real motion
            P(f'  IMU yaw (bias removed): std={math.degrees(psi.std()):.2f}°, yaw-rate std={np.std(g):.3f} rad/s')
            P(f'  Course ZeroKey:       std={math.degrees(thd.std()):.2f}°')
            P(f'  Cross-track reconstructed from IMU: std={1000 * ei.std():.1f} mm  (period ≈{dominant_period(tw, ei):.2f} s)')
            P(f'  ▶ Ratio std(ZK)/std(IMU) = {ratio:.2f}   cross-track correlation = {c_e:+.2f}   '
              f'heading correlation = {c_h:+.2f}')
            P(f'  ▶ Split: real motion ≈ {1000 * ei.std():.1f} mm   |   ZeroKey measurement noise ≈ {1000 * noise:.1f} mm (std)')
            res.update(ti=ti - T0, psi=sg * psi, e_imu=e_imu, tv=tv - T0, th_zk=thd)
            flags['zk_noise_dominant'] = noise > 1.5 * ei.std()
            flags['robot_really_zigzags'] = ei.std() > 1.5 * noise and c_e > 0.5
            flags['_ratio'], flags['_corr'] = ratio, c_e
            flags['_noise'], flags['_real'] = noise, ei.std()

    # ---- 5. /motor_pwm (Simulink or teleop) and command -> response delay ----
    P('\n[5] /motor_pwm at the NUC (commands before serial)')
    lag = None
    if pwm is not None and pwm['t_recv'].size > 20:
        sp = dt_stats(pwm['t_recv'])
        P(f"  samples={sp['n']}  rate={sp['rate']:.1f} Hz  dt median={sp['med']:.1f} ms  p95={sp['p95']:.1f}  "
          f"max={sp['max']:.0f} ms   gaps >50 ms: {int((sp['d'] > 50).sum())}")
        flags['pwm_gaps'] = (sp['d'] > 50).sum() > 0.005 * sp['n'] or sp['p95'] > 1.5 * sp['med'] + 5
        flags['_pwm_rate'] = sp['rate']
        Tq, Sq = pwm_to_TS(pwm['L'], pwm['R'])
        mm = (pwm['t_recv'] - T0 >= w0) & (pwm['t_recv'] - T0 <= w1)
        if mm.sum() > 20:
            P(f'  In the straight segment: steering S std={Sq[mm].std():.1f} count, dominant period ≈'
              f'{dominant_period(pwm["t_recv"][mm], Sq[mm]):.2f} s')
        if imu is not None and Sq.std() > 1:
            ax = args.yaw_axis if args.yaw_axis != 'auto' else max('xyz', key=lambda k: np.nanstd(imu['g' + k]))
            lag, cc = xcorr_lag(pwm['t_recv'], Sq, imu['t_recv'], imu['g' + ax])
            P(f'  ▶ Delay steering S -> IMU yaw rate: {1000 * lag:.0f} ms (|corr|={min(1.0, abs(cc)):.2f})  '
              f'[includes serial + Arduino loop + motor dynamics]')
            flags['_lag'] = lag
        else:
            P('  Steering command constant -> delay cannot be measured (use key t in teleop to create a steering step).')
    else:
        P('  No /motor_pwm.')

    # ---- 6. Conclusions ----
    P('\n[6] Preliminary assessment')
    if flags.get('zk_noise_dominant'):
        P('  • Zigzag in the ZeroKey position is much larger than the real rotation (IMU) and uncorrelated')
        P('    -> mostly ZeroKey MEASUREMENT ERROR. If auto mode follows this noise, filter it / lower the cross-track gain.')
    elif flags.get('robot_really_zigzags'):
        P('  • The robot REALLY sways (confirmed by IMU). If this was an open-loop run (RC/teleop) -> mechanics/tracks/allocation.')
        P('    If it was an auto run -> the control loop oscillates: see the delay in [5] and the jitter in [1][2].')
    elif '_ratio' in flags:
        P(f'  • Both are of similar size: ZeroKey noise ≈{1000 * flags["_noise"]:.1f} mm, real sway ≈{1000 * flags["_real"]:.1f} mm '
          f'(correlation {flags["_corr"]:+.2f}). Record a longer straight run (≥3 m) or set --t0/--t1 to be sure.')
    if flags.get('us_bad'):
        P('  • us_state does not stay at 3 -> poor ultrasonic position, prone to jumps (check anchor occlusion).')
    if flags.get('zk_jumps'):
        P(f'  • {nj} position outliers >{1000 * args.jump_m:.0f} mm -> ZeroKey point-jump measurement errors.')
    if flags.get('zk_gaps') or flags.get('zk_lost') or flags.get('zk_jitter'):
        P('  • The ZeroKey stream to the NUC has gaps/loss/jitter from the transport (not the ECD) -> check Wi-Fi/SignalR.')
    if flags.get('pwm_gaps'):
        P('  • /motor_pwm from Simulink arrives unevenly at the NUC -> Windows <-> NUC communication (DDS/Wi-Fi) problem.')
    lg = flags.get('_lag')
    if lg is not None and np.isfinite(lg):
        if lg > 0.15:
            P(f'  • Command -> response delay {1000 * lg:.0f} ms is large. Suspect the Arduino serial buffer (see notes).')
            P('    Compare pc_100hz with pc_20hz: if 100 Hz is clearly slower -> the Arduino cannot keep up reading.')
        else:
            P(f'  • Command -> response delay {1000 * lg:.0f} ms: acceptable.')

    txt = '\n'.join(rep)
    print(txt)
    with open(os.path.join(d, 'report.txt'), 'w') as f:
        f.write(txt + '\n')

    # ---- Plots ----
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except Exception:
        print('(no matplotlib -> skipping figures)')
        return
    fig, axs = plt.subplots(3, 2, figsize=(14, 12))
    a = axs[0, 0]
    a.plot(X, Z, '.-', ms=2, lw=0.5)
    a.plot(X[m], Z[m], 'r.', ms=2, label='analyzed segment')
    a.set_aspect('equal', 'datalim'); a.set_xlabel('x ngang [m]'); a.set_ylabel('z cao [m]')
    a.set_title('ZeroKey trajectory on the wall'); a.legend(); a.grid(True)

    a = axs[0, 1]
    a.plot(tr[1:], s['d'], '.', ms=2, label='ZeroKey dt')
    if pwm is not None and pwm['t_recv'].size > 2:
        a.plot(pwm['t_recv'][1:] - T0, np.diff(pwm['t_recv']) * 1000, '.', ms=1, label='/motor_pwm dt')
    a.set_yscale('log'); a.set_xlabel('t [s]'); a.set_ylabel('dt [ms]')
    a.set_title('Packet interval at the NUC'); a.legend(); a.grid(True, which='both')

    a = axs[1, 0]
    if 'e_zk' in res:
        a.plot(res['tw'], 1000 * res['e_zk'], label='ZeroKey')
    if 'e_imu' in res:
        a.plot(res['ti'], 1000 * res['e_imu'], label='reconstructed from IMU (real motion)')
    a.set_xlabel('t [s]'); a.set_ylabel('cross-track [mm]'); a.set_title('Cross-track on the straight segment')
    a.legend(); a.grid(True)

    a = axs[1, 1]
    if 'th_zk' in res:
        a.plot(res['tv'], np.degrees(res['th_zk']), label='course ZeroKey')
    if 'psi' in res:
        a.plot(res['ti'], np.degrees(res['psi']), label='IMU yaw (integrated gyro)')
    a.set_xlabel('t [s]'); a.set_ylabel('[deg]'); a.set_title('Heading (detrended)'); a.legend(); a.grid(True)

    a = axs[2, 0]
    if pwm is not None and pwm['t_recv'].size > 2:
        _, Sq = pwm_to_TS(pwm['L'], pwm['R'])
        a.plot(pwm['t_recv'] - T0, Sq, lw=0.7, label='steering S from /motor_pwm [count]')
        if imu is not None:
            ax = args.yaw_axis if args.yaw_axis != 'auto' else max('xyz', key=lambda k: np.nanstd(imu['g' + k]))
            a2 = a.twinx()
            a2.plot(imu['t_recv'] - T0, imu['g' + ax], 'r', lw=0.5, alpha=0.7)
            a2.set_ylabel(f'gyro {ax} [rad/s]', color='r')
        ttl = 'Steering command vs yaw rate'
        if lag is not None and np.isfinite(lag):
            ttl += f'  (delay ≈ {1000 * lag:.0f} ms)'
        a.set_title(ttl); a.set_xlabel('t [s]'); a.legend(loc='upper left'); a.grid(True)

    a = axs[2, 1]
    if jit is not None:
        a.plot(jit[0], jit[1], '.', ms=2)
        a.set_title('ECD -> NUC latency jitter'); a.set_xlabel('t [s]'); a.set_ylabel('[ms]'); a.grid(True)
    fig.tight_layout()
    out = os.path.join(d, 'report.png')
    fig.savefig(out, dpi=120)
    print(f'\n🖼  {out}\n📝 {os.path.join(d, "report.txt")}')



# ---------------------------------------------------------------------------
# [7] SAWTOOTH ANALYSIS (Xsens IMU as reference)
# ---------------------------------------------------------------------------
def _movavg(x, k):
    import numpy as np
    k = max(1, int(k))
    return np.convolve(x, np.ones(k) / k, mode='same')


def _read_meta(d):
    m = {}
    try:
        with open(os.path.join(d, 'meta.txt')) as f:
            for line in f:
                if '=' in line:
                    k, v = line.rstrip('\n').split('=', 1)
                    m[k] = v
    except OSError:
        pass
    return m


def _wall_frame(P):
    """Fit the wall plane with SVD. Returns centre c, normal n, horizontal axis eu, vertical axis ev."""
    import numpy as np
    c = P.mean(0)
    n = np.linalg.svd(P - c, full_matrices=False)[2][2]
    if n[1] < 0:
        n = -n
    ez = np.array([0, 0, 1.0])
    ev = ez - n * (ez @ n)
    ev /= np.linalg.norm(ev)
    eu = np.cross(ev, n)
    return c, n, eu, ev


def _quat_rate(t, q):
    """|ω| [rad/s] from a quaternion series (w,x,y,z) — independent of the axis convention."""
    import numpy as np
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    dots = np.abs(np.sum(q[1:] * q[:-1], axis=1)).clip(0, 1)
    ang = 2 * np.arccos(dots)
    dt = np.diff(t)
    ok = dt > 1e-3
    return t[1:][ok], ang[ok] / dt[ok]


def sawtooth_analysis(d, args):
    import numpy as np
    meta = _read_meta(d)
    pos = load_csv(os.path.join(d, 'zk_pos.csv'))
    vel = load_csv(os.path.join(d, 'zk_vel.csv'))
    ori = load_csv(os.path.join(d, 'zk_ori.csv'))
    imu = load_csv(os.path.join(d, 'imu.csv'))
    name = os.path.basename(os.path.normpath(d))
    row = dict(run=name, insmode=meta.get('insmode', '?'), fw=meta.get('firmware', '?'))
    L = []
    P_ = L.append
    P_(f'\n[7] SAWTOOTH — {name}  (INSMODE={row["insmode"]}, FW={row["fw"]})')
    if pos is None or pos['t_recv'].size < 50 or imu is None or imu['t_recv'].size < 200:
        P_('  Missing zk_pos or imu data.')
        print('\n'.join(L))
        return row
    t = pos['t_recv']
    T0 = t[0]
    P = np.vstack([pos['x'], pos['y'], pos['z']]).T
    c, n, eu, ev = _wall_frame(P)
    pu, pv, pn = (P - c) @ eu, (P - c) @ ev, (P - c) @ n
    rate = (t.size - 1) / (t[-1] - t[0])
    row['rate'] = rate

    # velocity: use /zerokey/vel if it is real, otherwise (INSMODE 0/1) the derivative of the smoothed position
    vel_ok = vel is not None and vel['t_recv'].size == t.size and np.nanmax(np.abs(np.r_[vel['vx'], vel['vz']])) > 1e-4
    if vel_ok:
        V = np.vstack([vel['vx'], vel['vy'], vel['vz']]).T
        vu, vv = V @ eu, V @ ev
        vsrc = 'ZeroKey /zerokey/vel'
    else:
        k = max(3, int(round(rate * 1.0)))
        su, sv = _movavg(pu, k), _movavg(pv, k)
        vu, vv = np.gradient(su, t), np.gradient(sv, t)
        vsrc = 'position derivative (1 s smoothing) — no ZeroKey velocity'
    sp = np.hypot(vu, vv)
    P_(f'  Update rate {rate:.1f} Hz; velocity from: {vsrc}')

    # (a) jerks: measured displacement deviates from velocity by > 10 mm/step; consecutive steps grouped into 1 event
    dt = np.clip(np.diff(t), 0.02, 0.3)
    du = np.diff(pu) - vu[:-1] * dt
    dv = np.diff(pv) - vv[:-1] * dt
    mov = _movavg(sp, max(1, int(rate / 2)))[:-1] > args.vmove
    big = mov & (np.hypot(du, dv) > 0.010)
    ev_idx = np.where(big)[0]
    events = []
    if ev_idx.size:
        a0 = pr = ev_idx[0]
        for k in ev_idx[1:]:
            if k - pr > 2:
                events.append((a0, pr))
                a0 = k
            pr = k
        events.append((a0, pr))
    sizes = np.array([np.hypot(du[a:b + 1].sum(), dv[a:b + 1].sum()) for a, b in events]) * 1000
    tmov = mov.sum() / rate
    big30 = int((sizes > 30).sum()) if sizes.size else 0
    row['move_s'] = tmov
    row['jump30_per_s'] = big30 / tmov if tmov > 1 else np.nan
    row['jump_med_mm'] = float(np.median(sizes)) if sizes.size else 0.0
    row['jump_max_mm'] = float(sizes.max()) if sizes.size else 0.0
    P_(f'  (a) Jerks while moving ({tmov:.0f} s moving): {len(events)} events >10 mm, {big30} events >30 mm '
       f'({row["jump30_per_s"]:.2f}/s); median size {row["jump_med_mm"]:.0f} mm, largest {row["jump_max_mm"]:.0f} mm')

    # (b) deviation from the wall plane (robot is always on the wall -> true value = 0)
    mv_full = np.r_[mov, mov[-1]]
    pn_mov = pn[mv_full] * 1000
    tilt = math.degrees(math.asin(min(1.0, abs(n[2]))))
    acc = np.array([np.nanmean(imu['a' + k]) for k in 'xyz'])
    imu_tilt = math.degrees(math.asin(min(1.0, abs(acc[2]) / np.linalg.norm(acc))))
    row['normal_std_mm'] = float(pn_mov.std()) if pn_mov.size else np.nan
    row['tilt_deg'] = tilt
    P_(f'  (b) Deviation from wall plane while moving: std {row["normal_std_mm"]:.0f} mm, p99 {np.percentile(np.abs(pn_mov), 99) if pn_mov.size else np.nan:.0f} mm; '
       f'ZeroKey wall plane tilt {tilt:.1f}° (IMU: wall tilted {imu_tilt:.1f}° from vertical)')

    # (c) each straight stroke: ZeroKey lateral error vs real motion from the Xsens gyro
    ti = imu['t_recv']
    ax = args.yaw_axis if args.yaw_axis != 'auto' else max('xyz', key=lambda k: np.nanstd(imu['g' + k]))
    gz = imu['g' + ax]
    psi_all = np.concatenate([[0], np.cumsum(0.5 * (gz[1:] + gz[:-1]) * np.diff(ti))])
    m = _movavg(sp, max(1, int(rate * 0.3))) > max(args.vmove, 0.06)
    strokes = []
    i = 0
    while i < m.size:
        if m[i]:
            j = i
            while j < m.size and m[j]:
                j += 1
            if t[j - 1] - t[i] >= 2.5:
                strokes.append((i, j))
            i = j
        else:
            i += 1
    P_(f'  (c) Straight strokes (≥2.5 s): {len(strokes)} strokes')
    P_('      t[s]        len[m]  IMU yaw chg[°]    real sway[mm]  ZK std/pp[mm]      ZK err[mm]')
    good = []
    for a, b in strokes:
        tw = t[a:b]
        X = np.vstack([pu[a:b] - pu[a:b].mean(), pv[a:b] - pv[a:b].mean()])
        dirv = np.linalg.svd(X, full_matrices=False)[0][:, 0]
        nr = np.array([-dirv[1], dirv[0]])
        along = dirv @ X
        e = detrend(tw, nr @ X)
        Lseg = abs(along[-1] - along[0])
        vm = Lseg / (tw[-1] - tw[0])
        mi = (ti >= tw[0]) & (ti <= tw[-1])
        if mi.sum() < 20 or Lseg < 0.3:
            continue
        psi = psi_all[mi] - psi_all[mi].mean()
        yaw_span = math.degrees(np.ptp(psi_all[mi]))
        best = None
        for sg in (1, -1):
            ei = np.concatenate([[0], np.cumsum(vm * np.sin(sg * psi[1:]) * np.diff(ti[mi]))])
            ei = np.interp(tw, ti[mi], detrend(ti[mi], ei))
            r = (e - ei).std()
            if best is None or r < best[0]:
                best = (r, ei)
        err, ei = best
        rec = dict(t0=tw[0] - T0, t1=tw[-1] - T0, L=Lseg, yaw=yaw_span, real=ei.std() * 1000,
                   zk=e.std() * 1000, pp=np.ptp(e) * 1000, err=err * 1000)
        mark = '  ← truly straight' if yaw_span < 5 else ''
        P_(f'      {rec["t0"]:5.1f}-{rec["t1"]:5.1f}  {Lseg:5.2f}   {yaw_span:6.1f}          {rec["real"]:6.1f}       '
           f'{rec["zk"]:5.1f} / {rec["pp"]:4.0f}       {rec["err"]:6.1f}{mark}')
        if yaw_span < 5:
            good.append(rec)
    if good:
        row['n_straight'] = len(good)
        row['err_med_mm'] = float(np.median([g['err'] for g in good]))
        row['pp_max_mm'] = float(np.max([g['pp'] for g in good]))
        P_(f'      -> {len(good)} truly straight strokes (IMU <5°): ZK error median {row["err_med_mm"]:.1f} mm, largest peak–peak {row["pp_max_mm"]:.0f} mm')
    else:
        row['n_straight'] = 0
        P_('      -> No stroke is straight enough (IMU <5°). Adjust the RC trim or drive shorter, straighter strokes.')

    # (d) rotation rate: |ω| ZeroKey (from quaternion) vs |ω| Xsens (gyro) — independent of axis convention
    if ori is not None and ori['t_recv'].size > 50:
        q = np.vstack([ori['qw'], ori['qx'], ori['qy'], ori['qz']]).T
        if np.ptp(q, axis=0).max() > 1e-4:
            tq, wq = _quat_rate(ori['t_recv'], q)
            wq = _movavg(wq, max(1, int(rate * 0.25)))
            wx = np.linalg.norm(np.vstack([imu['gx'], imu['gy'], imu['gz']]), axis=0)
            wx = _movavg(wx, 25)
            tg = np.arange(max(tq[0], ti[0]), min(tq[-1], ti[-1]), 0.05)
            a1, a2 = np.interp(tg, tq, wq), np.interp(tg, ti, wx)
            cc = np.corrcoef(a1, a2)[0, 1] if a1.std() > 0 and a2.std() > 0 else np.nan
            rms = math.degrees(np.sqrt(np.mean((a1 - a2) ** 2)))
            ang_zk = math.degrees(np.sum(wq[:-1] * np.diff(tq)))
            ang_x = math.degrees(np.sum(wx[:-1] * np.diff(ti)))
            row['rot_corr'] = cc
            row['rot_rms_dps'] = rms
            P_(f'  (d) Rotation rate |ω| ZeroKey vs Xsens: correlation {cc:+.2f}, RMS difference {rms:.1f} °/s; '
               f'total rotation ZK {ang_zk:.0f}° vs Xsens {ang_x:.0f}°')
        else:
            P_('  (d) ZeroKey outputs no orientation (INSMODE 0?) — skipping orientation comparison.')

    # verdict
    j = row['jump30_per_s']
    ppm = row.get('pp_max_mm', np.nan)
    em = row.get('err_med_mm', np.nan)
    if np.isnan(j):
        verdict = 'NOT ENOUGH DATA (too little driving)'
    elif j >= 0.3 or (ppm == ppm and ppm >= 100):
        verdict = 'SAWTOOTH REMAINS'
    elif row.get('n_straight', 0) == 0:
        verdict = 'FEW JERKS, but no truly straight stroke to confirm'
    elif j < 0.1 and ppm < 50 and em < 10:
        verdict = 'PASS — no significant sawtooth'
    else:
        verdict = 'IMPROVED BUT STILL PRESENT'
    row['verdict'] = verdict
    P_(f'  ▶ Verdict: {verdict}   (PASS when: <0.1 jerks >30 mm per s, peak–peak <50 mm and median error <10 mm on truly straight strokes; SAWTOOTH REMAINS when ≥0.3 jerks/s or peak–peak ≥100 mm)')
    txt = '\n'.join(L)
    print(txt)
    with open(os.path.join(d, 'report_sawtooth.txt'), 'w') as f:
        f.write(txt + '\n')

    # figure
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
        tr = t - T0
        axs[0].plot(tr, pn * 1000, '.', ms=2, color='#7d3c98')
        axs[0].set_ylabel('off-wall deviation [mm]')
        axs[0].set_title(f'{name}  INSMODE={row["insmode"]}  FW={row["fw"]}  — {verdict}')
        for a, b in events:
            axs[0].axvline(tr[a], color='#eb6834', lw=0.6, alpha=0.6)
        axs[1].plot(tr, sp, lw=0.8)
        axs[1].set_ylabel('speed [m/s]')
        for g in good:
            axs[1].axvspan(g['t0'], g['t1'], color='#2a78d6', alpha=0.15)
        axs[2].plot(ti - T0, np.degrees(psi_all), color='k', lw=1)
        axs[2].set_ylabel('Xsens heading [°]')
        axs[2].set_xlabel('t [s]   (orange lines = jerks, green background = truly straight strokes)')
        for a_ in axs:
            a_.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(d, 'report_sawtooth.png'), dpi=110)
        plt.close(fig)
    except Exception:
        pass
    return row


def print_summary_table(rows):
    import numpy as np
    def f(v, fmt):
        try:
            return fmt.format(v) if v == v else '–'
        except (TypeError, ValueError):
            return '–'
    print('\n=== RUN COMPARISON ===')
    hdr = f'{"run":34s} {"INS":>3s} {"FW":>10s} {"Hz":>5s} {"strk":>4s} {"zkErr":>6s} {"ppMax":>6s} {"jerk/s":>7s} {"jerkMax":>7s} {"wall":>6s} {"ωcorr":>6s}  verdict'
    print(hdr)
    for r in rows:
        print(f'{r["run"][:34]:34s} {str(r.get("insmode","?")):>3s} {str(r.get("fw","?"))[:10]:>10s} '
              f'{f(r.get("rate",np.nan),"{:.1f}"):>5s} {r.get("n_straight",0):>4d} {f(r.get("err_med_mm",np.nan),"{:.1f}"):>6s} '
              f'{f(r.get("pp_max_mm",np.nan),"{:.0f}"):>6s} {f(r.get("jump30_per_s",np.nan),"{:.2f}"):>7s} '
              f'{f(r.get("jump_max_mm",np.nan),"{:.0f}"):>7s} {f(r.get("normal_std_mm",np.nan),"{:.0f}"):>6s} '
              f'{f(r.get("rot_corr",np.nan),"{:+.2f}"):>6s}  {r.get("verdict","")}')
    print('  strk = truly straight strokes; zkErr = median ZeroKey error on truly straight strokes [mm]; ppMax = largest peak–peak [mm]; '
          'jerk/s = jerks >30 mm per second of driving; wall = std of off-wall deviation [mm]; ωcorr = ZK–Xsens rotation-rate correlation')


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)

    r = sub.add_parser('record', help='record logs (+ optional teleop)')
    r.add_argument('--tag', default='run')
    r.add_argument('--insmode', default='?', help='INSMODE set on the gateway (0/1/2) — written to meta.txt')
    r.add_argument('--fw', default='?', help='mobile/gateway firmware version — written to meta.txt')
    r.add_argument('--note', default='', help='free-text note (e.g. "after FW update", "RC trim adjusted")')
    r.add_argument('--outroot', default='~/tbh_mc/logs/zk_logs')
    r.add_argument('--teleop', action='store_true', help='keyboard driving via /motor_pwm (CH5 = AUTO)')
    r.add_argument('--rate', type=float, default=100.0, help='/motor_pwm publish rate in teleop [Hz] (use 20: no rate limit / firmware watchdog yet)')
    r.add_argument('--dv', type=float, default=0.05)
    r.add_argument('--dw', type=float, default=0.05)
    r.add_argument('--vmax', type=float, default=0.3, help='|V| limit in teleop (scale -0.5..0.5)')
    r.add_argument('--doublet-w', type=float, default=0.15)
    # allocation (defaults = Arduino manual; adjust to match Simulink calc_pwm_v2)
    r.add_argument('--P', type=float, default=400.0)
    r.add_argument('--db', type=float, default=47.0)
    r.add_argument('--eps', type=float, default=20.0)
    r.add_argument('--turncap', type=float, default=1.0)
    r.add_argument('--throttle-sign', type=float, default=1.0)
    r.add_argument('--steer-sign', type=float, default=1.0)

    a = sub.add_parser('analyze', help='analyze a log directory')
    a.add_argument('dirs', nargs='+', help='one or more log directories (several -> prints a comparison table)')
    a.add_argument('--no-basic', action='store_true', help='skip the basic report [1]-[6], run only the sawtooth part [7]')
    a.add_argument('--t0', type=float, default=None, help='start of straight segment [s from first ZeroKey sample]')
    a.add_argument('--t1', type=float, default=None)
    a.add_argument('--yaw-axis', default='z', choices=['x', 'y', 'z', 'auto'],
                   help='gyro axis perpendicular to the wall (default z)')
    a.add_argument('--jump-m', type=float, default=0.05, help='position outlier threshold [m]')
    a.add_argument('--vmove', type=float, default=0.05, help='speed threshold for "moving" [m/s]')

    args = ap.parse_args()
    if args.cmd == 'record':
        run_record(args)
    else:
        rows = []
        for d in args.dirs:
            args.dir = d
            if not args.no_basic:
                run_analyze(args)
            rows.append(sawtooth_analysis(os.path.expanduser(d), args))
        if len(rows) > 1:
            print_summary_table(rows)


if __name__ == '__main__':
    main()