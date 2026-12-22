#!/usr/bin/env python3
"""zk_heading_monitor.py - live check: does the ZeroKey heading follow the Xsens heading?  (read-only, publishes nothing)

Runs on the NUC as an extra terminal (T6), next to the Xsens node (T1) and zerokey_bridge.py (T3).
ROS 2 Jazzy, ROS_DOMAIN_ID from the environment (63).

Subscribes (types / QoS as published):
  /imu/data             sensor_msgs/Imu               qos_profile_sensor_data (as heading_hold.py)
  /zerokey/orientation  geometry_msgs/QuaternionStamped  RELIABLE, depth 10 (zerokey_bridge.py publisher, depth 10)
  /zerokey/position     geometry_msgs/PointStamped     RELIABLE, depth 10 (header stamp = orientation stamp)
  /zerokey/ins_seq, /zerokey/ins_state, /zerokey/us_state   std_msgs/Int32   RELIABLE, depth 10

Math = the INS2v2 Simulink blocks, ported line by line and stepped on the same 100 Hz grid with held
inputs and new-sample flags (TBH\\00_admin\\ins2_model_20261127\\src\\ and ins2v2_20261127\\L_sources\\src\\):
  psi0 heading    transform_state.m   yaw of conj(q_first) * q (Xsens), psi0 = 0 (robot facing up at start)
  gravity heading heading_src.m       theta_acc = fwd_axis - atan2(ay_f, ax_f), fwd_axis -90 deg, accel LP tau 0.3 s,
                                      complementary filter with gyro z (tau 1.0 s), gyro bias = mean gz of the still
                                      start (frozen at the first |gz - bias| > 1 deg/s after >= 10 samples)
  ZK attitude     zk_att_ins2.m       D3: at the reference, body z in the ZK world frame -> nearest world axis;
                                      q_rel = q * conj(q0) split into twist about that axis (dpsi_zk) and swing (off-axis)
  ZK heading      heading_src.m       theta_zk = theta_init + dpsi_zk, theta_init = gravity heading at the reference
                                      (theta_ref_mode 'gravity', zk_heading_init 'xsens_at_arm'); jump filter 5 deg /
                                      2 confirming samples; ZK rate = d(theta_zk)/dt over ZK header stamps, LP 0.10 s
  Parameters = params_internal.m (ins2v2.src, zk_att_prm [5 20 1]).
Reference time: after 2 s still (|gz| < 1 deg/s, IMU and ZK orientation present), or key 'r' (re-align).
Offline check vs the Simulink log: TBH\\00_admin\\zk_heading_monitor\\test_offline.py.

Usage:  python3 zk_heading_monitor.py [--plot] [--still 2.0] [--warn-diff 5] [--warn-off 20]
CSV:    ~/tbh_mc/logs/heading_monitor/hm_YYYYMMDD_HHMMSS.csv (a row at every 10 ms step with a new IMU or ZK sample)
"""
import argparse
import math
import os
import sys
import time

D2R = math.pi / 180.0
R2D = 180.0 / math.pi

# ----------------------------------------------------------------------------- parameters (params_internal.m)
SRC = dict(fwd_axis_deg=-90.0, tau_acc=0.3, tau_cf=1.0, bias_lim_dps=1.0, n_bias_min=10,
           jump_deg=5.0, jump_confirm=2, tau_rate_zk=0.10, dt_min_zk=0.02)
ZK_ATT_PRM = (5.0, 20.0, 1.0)        # warn_dpsi_deg, warn_off_deg, att_sign (zk_mode 2)
TS = 0.01                             # model step [s]


def wr(a):
    return math.atan2(math.sin(a), math.cos(a))


def wrd(d):
    return (d + 180.0) % 360.0 - 180.0          # = MATLAB mod(d + 180, 360) - 180


def qmul(p, q):
    return (p[0]*q[0] - p[1]*q[1] - p[2]*q[2] - p[3]*q[3],
            p[0]*q[1] + p[1]*q[0] + p[2]*q[3] - p[3]*q[2],
            p[0]*q[2] - p[1]*q[3] + p[2]*q[0] + p[3]*q[1],
            p[0]*q[3] + p[1]*q[2] - p[2]*q[1] + p[3]*q[0])


def qnorm(q):
    return math.sqrt(sum(c * c for c in q))


# ----------------------------------------------------------------------------- transform_state.m (psi only)
class TransformState:
    def __init__(self, psi0=0.0):
        self.psi0 = psi0
        self.q_off = None

    def step(self, q):
        nq = qnorm(q)
        if nq < 0.5:
            return self.psi0
        q = tuple(c / nq for c in q)
        if self.q_off is None:
            self.q_off = q
        w1, x1, y1, z1 = self.q_off[0], -self.q_off[1], -self.q_off[2], -self.q_off[3]
        w2, x2, y2, z2 = q
        rw = w1*w2 - x1*x2 - y1*y2 - z1*z2
        rx = w1*x2 + x1*w2 + y1*z2 - z1*y2
        ry = w1*y2 - x1*z2 + y1*w2 + z1*x2
        rz = w1*z2 + x1*y2 - y1*x2 + z1*w2
        dpsi = math.atan2(2*(rw*rz + rx*ry), 1 - 2*(ry*ry + rz*rz))
        return math.atan2(math.sin(dpsi + self.psi0), math.cos(dpsi + self.psi0))


# ----------------------------------------------------------------------------- zk_att_ins2.m
class ZkAtt:
    def __init__(self, prm=ZK_ATT_PRM):
        self.warn_dpsi, self.warn_off, self.att_sign = prm
        self.q0 = (1.0, 0.0, 0.0, 0.0)
        self.a = (0.0, 0.0, 1.0)
        self.have_ref = False
        self.last_ref = 0.0
        self.aid = 0

    def step(self, q, ref_on):
        out = dict(dpsi_zk=0.0, offaxis=0.0, axis_id=self.aid, att_valid=0)
        nq = qnorm(q)
        ref = ref_on > 0.5
        if ref and self.last_ref < 0.5:
            self.have_ref = False                   # new reference
        self.last_ref = 1.0 if ref else 0.0
        if not ref:
            self.have_ref = False
        if nq < 0.5:
            return out
        q = tuple(c / nq for c in q)
        if ref and not self.have_ref:
            self.q0 = q
            self.have_ref = True
            w, x, y, z = q
            b0 = (2*(x*z + w*y), 2*(y*z - w*x), 1 - 2*(x*x + y*y))     # third column of R(q0) = body z in world
            k = max(range(3), key=lambda i: abs(b0[i]))                 # first max, as MATLAB max
            s = 1.0 if b0[k] > 0 else (-1.0 if b0[k] < 0 else 1.0)
            a = [0.0, 0.0, 0.0]
            a[k] = s
            self.a = tuple(a)
            self.aid = (k + 1) * int(s)
        out['axis_id'] = self.aid
        if not self.have_ref:
            return out
        qc = (self.q0[0], -self.q0[1], -self.q0[2], -self.q0[3])
        r = qmul(q, qc)
        if r[0] < 0:
            r = tuple(-c for c in r)
        tw_s = r[1]*self.a[0] + r[2]*self.a[1] + r[3]*self.a[2]
        dpsi = 2 * math.atan2(tw_s, r[0])
        tw = (r[0], tw_s*self.a[0], tw_s*self.a[1], tw_s*self.a[2])
        ntw = qnorm(tw)
        if ntw < 1e-12:
            sw_w = 1.0
        else:
            tw = tuple(c / ntw for c in tw)
            sw = qmul(r, (tw[0], -tw[1], -tw[2], -tw[3]))
            sw_w = abs(sw[0])
        out['dpsi_zk'] = self.att_sign * wrd(dpsi * R2D)
        out['offaxis'] = 2 * math.acos(min(1.0, sw_w)) * R2D
        out['att_valid'] = 1
        return out


# ----------------------------------------------------------------------------- heading_src.m (gravity + ZK parts)
class HeadingSrc:
    """theta_ref_id = 1 (gravity), zk_init_id = 0 (xsens_at_arm): theta_init = gravity heading at the reference."""

    def __init__(self, S=SRC):
        self.S = S
        self.t_imu = -1.0
        self.axf = self.ayf = 0.0
        self.have_a = False
        self.thg = 0.0
        self.have_g = False
        self.sb = 0.0
        self.nb = 0
        self.b = 0.0
        self.moving = False
        self.have_ref = False
        self.th0 = 0.0
        self.acc = 0.0
        self.pend = 0.0
        self.npend = 0
        self.U = 0.0
        self.r = 0.0
        self.s_last = 0.0
        self.nrej = 0
        self.th_init_ok = False

    def step(self, t, psi, gz, ax, ay, imu_new, dpsi_zk, att_valid, zk_stamp):
        S = self.S
        g = gz
        if imu_new:
            dt = TS if self.t_imu < 0 else max(1e-3, min(0.2, t - self.t_imu))
            self.t_imu = t
            if not self.moving:
                if self.nb >= S['n_bias_min'] and abs(g - self.b) > S['bias_lim_dps'] * math.pi / 180:
                    self.moving = True
                else:
                    self.sb += g
                    self.nb += 1
                    self.b = self.sb / self.nb
            if not self.have_a:
                self.axf, self.ayf, self.have_a = ax, ay, True
            else:
                k = min(1.0, dt / S['tau_acc'])
                self.axf += k * (ax - self.axf)
                self.ayf += k * (ay - self.ayf)
            if math.sqrt(self.axf**2 + self.ayf**2) >= 3:
                ta = wr(S['fwd_axis_deg'] * math.pi / 180 - math.atan2(self.ayf, self.axf))
                if not self.have_g:
                    self.thg, self.have_g = ta, True
                else:
                    pred = self.thg + (g - self.b) * dt
                    self.thg = wr(pred + (dt / S['tau_cf']) * wr(ta - pred))
        th_acc = 0.0
        if math.sqrt(self.axf**2 + self.ayf**2) >= 3:
            th_acc = wr(S['fwd_axis_deg'] * math.pi / 180 - math.atan2(self.ayf, self.axf))
        th_grav = self.thg if self.have_g else psi
        th_xs = self.thg if self.have_g else psi           # theta_ref_id = 1

        valid = att_valid > 0.5
        d = dpsi_zk
        st = zk_stamp
        zk_new = False
        if not valid:
            self.have_ref = False
            self.th_init_ok = False
        elif not self.have_ref:
            self.have_ref = True
            self.acc = d
            self.npend = 0
            self.U = 0.0
            self.r = 0.0
            self.s_last = st
            self.th0 = th_xs                                  # one-time alignment to the Xsens (gravity) heading
            self.th_init_ok = True
        elif st != self.s_last and st > 0:
            zk_new = True
            dt = max(S['dt_min_zk'], st - self.s_last)
            self.s_last = st
            old = self.acc
            stp = wrd(d - self.acc)
            if abs(stp) <= S['jump_deg']:
                self.acc = d
                self.npend = 0
            elif self.npend > 0 and abs(wrd(d - self.pend)) <= S['jump_deg']:
                self.npend += 1
                self.pend = d
                if self.npend > S['jump_confirm']:
                    self.acc = d
                    self.npend = 0
                else:
                    self.nrej += 1
            else:
                self.npend = 1
                self.pend = d
                self.nrej += 1
            self.U += wrd(self.acc - old) * math.pi / 180
            a = dt / (S['tau_rate_zk'] + dt)
            self.r += a * ((wrd(self.acc - old) * math.pi / 180) / dt - self.r)
        ok = self.have_ref and self.th_init_ok
        th_zk = wr(self.th0 + self.acc * math.pi / 180) if ok else 0.0
        rate_zk = self.r if ok else 0.0
        return dict(th_grav=th_grav, th_acc=th_acc, gz_bias=self.b, th_zk=th_zk, rate_zk=rate_zk,
                    zk_hdg_ok=int(ok), zk_new=zk_new, zk_hdg_rej=self.nrej, th_init=self.th0)


class HeadingCore:
    """One 10 ms step of the three blocks, in the INS2v2 order (transform_state -> zk_att -> heading_src)."""

    def __init__(self):
        self.ts = TransformState(0.0)
        self.att = ZkAtt()
        self.hs = HeadingSrc()

    def step(self, t, imu_q, ax, ay, gz, imu_new, zk_q, zk_stamp, ref_on):
        psi = self.ts.step(imu_q)
        za = self.att.step(zk_q, ref_on)
        h = self.hs.step(t, psi, gz, ax, ay, imu_new, za['dpsi_zk'], za['att_valid'], zk_stamp)
        h.update(za)
        h['psi'] = psi
        if h['zk_hdg_ok']:
            h['diff'] = wrd((h['th_zk'] - h['th_grav']) * R2D)
        else:
            h['diff'] = float('nan')
        return h


# ----------------------------------------------------------------------------- live monitor (ROS 2)
CSV_COLS = ['t_s', 'wall_time', 'imu_new', 'zk_new_hdr', 'imu_arrival', 'imu_stamp', 'zk_arrival', 'zk_stamp',
            'zkpos_stamp', 'imu_qw', 'imu_qx', 'imu_qy', 'imu_qz', 'ax', 'ay', 'gz_dps', 'zk_qw', 'zk_qx', 'zk_qy', 'zk_qz',
            'ref_on', 'theta_xs_psi0_deg', 'theta_xs_grav_deg', 'theta_acc_deg', 'gz_bias_dps', 'theta_init_deg',
            'theta_zk_deg', 'dpsi_zk_deg', 'diff_deg', 'rate_zk_dps', 'offaxis_deg', 'axis_id', 'zk_hdg_ok', 'zk_hdg_rej',
            'ins', 'ins_state', 'us_state', 'pf', 'zk_hz', 'imu_hz']


def run_live(args):
    import collections
    import csv
    import select
    import threading
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from geometry_msgs.msg import QuaternionStamped, PointStamped
    from std_msgs.msg import Int32

    log_dir = os.path.expanduser('~/tbh_mc/logs/heading_monitor')
    os.makedirs(log_dir, exist_ok=True)
    csv_path = os.path.join(log_dir, time.strftime('hm_%Y%m%d_%H%M%S.csv'))

    class Monitor(Node):
        def __init__(self):
            super().__init__('zk_heading_monitor')
            zq = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
            self.create_subscription(QuaternionStamped, '/zerokey/orientation', self.on_zko, zq)
            self.create_subscription(PointStamped, '/zerokey/position', self.on_zkp, zq)
            self.create_subscription(Int32, '/zerokey/ins_seq', lambda m: self._set('ins', m.data), zq)
            self.create_subscription(Int32, '/zerokey/ins_state', lambda m: self._set('ins_state', m.data), zq)
            self.create_subscription(Int32, '/zerokey/us_state', lambda m: self._set('us_state', m.data), zq)
            self.core = HeadingCore()
            self.t0 = time.monotonic()
            self.imu = None           # (q, ax, ay, gz, stamp, arrival)
            self.imu_new = False
            self.zk_q = (0.0, 0.0, 0.0, 0.0)
            self.zk_stamp = 0.0
            self.zk_arr = float('nan')
            self.zk_new = False
            self.zkpos_stamp = float('nan')
            self.ins = self.ins_state = self.us_state = -1
            self.imu_arr = collections.deque()
            self.zk_arr_q = collections.deque()
            self.ref_on = 0.0
            self.realign = False
            self.still_t = 0.0
            self.last = None
            self.diffs = collections.deque()       # (t, diff) on new ZK samples
            self.n_print = 0
            self.t_print = 0.0
            self.t_sum = 10.0
            self.t_flush = 1.0
            self.plot_buf = collections.deque(maxlen=3000)
            self.f = open(csv_path, 'w', newline='')
            self.w = csv.writer(self.f)
            self.w.writerow(CSV_COLS)
            self.create_timer(TS, self.on_step)
            print(f'[hm] logging to {csv_path}')
            print(f'[hm] ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "(unset)")}. Keep the robot still {args.still:.1f} s '
                  "for the reference; press 'r' (+Enter if not a tty) to re-align. Ctrl+C to quit.")

        def _set(self, k, v):
            setattr(self, k, int(v))

        @staticmethod
        def _st(h):
            return h.stamp.sec + 1e-9 * h.stamp.nanosec

        def on_imu(self, m):
            o = m.orientation
            now = time.monotonic()
            self.imu = ((o.w, o.x, o.y, o.z), m.linear_acceleration.x, m.linear_acceleration.y,
                        m.angular_velocity.z, self._st(m.header), now)
            self.imu_new = True
            self.imu_arr.append(now)

        def on_zko(self, m):
            q = m.quaternion
            now = time.monotonic()
            self.zk_q = (q.w, q.x, q.y, q.z)
            self.zk_stamp = self._st(m.header)
            self.zk_arr = now
            self.zk_new = True
            self.zk_arr_q.append(now)

        def on_zkp(self, m):
            self.zkpos_stamp = self._st(m.header)

        def rate(self, dq, now):
            while dq and now - dq[0] > 1.0:
                dq.popleft()
            return len(dq)

        def on_step(self):
            now = time.monotonic()
            t = now - self.t0
            if self.imu is None:
                if t > 3.0 and int(t * 5) % 25 == 0:
                    print('[hm] waiting for /imu/data ...')
                return
            q, ax, ay, gz, ist, iarr = self.imu
            imu_new, zk_new = self.imu_new, self.zk_new
            self.imu_new = self.zk_new = False
            # reference: 2 s still with IMU + ZK orientation, or 'r'
            if self.realign:
                self.realign = False
                self.ref_on = 0.0
                self.still_t = 0.0
                print("[hm] re-align: new reference after the robot is still again")
            if self.ref_on < 0.5:
                still = abs(gz) < 1.0 * D2R and qnorm(self.zk_q) >= 0.5
                self.still_t = self.still_t + TS if still else 0.0
                if self.still_t >= args.still:
                    self.ref_on = 1.0
                    print(f'[hm] reference taken at t = {t:.2f} s')
            h = self.core.step(t, q, ax, ay, gz, imu_new, self.zk_q, self.zk_stamp, self.ref_on)
            zk_hz, imu_hz = self.rate(self.zk_arr_q, now), self.rate(self.imu_arr, now)
            pf = 10 * self.ins_state + self.us_state if self.ins_state >= 0 and self.us_state >= 0 else -1
            if h['zk_new'] and h['zk_hdg_ok']:
                self.diffs.append((t, h['diff']))
            self.last = (t, h, zk_hz, imu_hz, pf, gz)
            if imu_new or zk_new:
                self.w.writerow([f'{t:.3f}', f'{time.time():.3f}', int(imu_new), int(zk_new), f'{iarr - self.t0:.4f}',
                                 f'{ist:.6f}', f'{self.zk_arr - self.t0:.4f}', f'{self.zk_stamp:.6f}', f'{self.zkpos_stamp:.6f}',
                                 *[f'{c:.6f}' for c in q], f'{ax:.4f}', f'{ay:.4f}', f'{gz * R2D:.3f}',
                                 *[f'{c:.6f}' for c in self.zk_q], int(self.ref_on),
                                 f'{h["psi"] * R2D:.3f}', f'{h["th_grav"] * R2D:.3f}', f'{h["th_acc"] * R2D:.3f}',
                                 f'{h["gz_bias"] * R2D:.4f}', f'{h["th_init"] * R2D:.3f}',
                                 f'{h["th_zk"] * R2D:.3f}', f'{h["dpsi_zk"]:.3f}', f'{h["diff"]:.3f}',
                                 f'{h["rate_zk"] * R2D:.3f}', f'{h["offaxis"]:.3f}', h['axis_id'], h['zk_hdg_ok'],
                                 h['zk_hdg_rej'], self.ins, self.ins_state, self.us_state, pf, zk_hz, imu_hz])
            if args.plot:
                self.plot_buf.append((t, h['th_grav'] * R2D, h['psi'] * R2D,
                                      h['th_zk'] * R2D if h['zk_hdg_ok'] else float('nan'), h['diff']))
            if t >= self.t_print:
                self.t_print = t + 0.2
                self.print_line()
            if t >= self.t_sum:
                self.t_sum = t + 10.0
                self.print_summary(t)
            if t >= self.t_flush:
                self.t_flush = t + 1.0
                self.f.flush()

        def print_line(self):
            t, h, zk_hz, imu_hz, pf, gz = self.last
            if self.n_print % 25 == 0:
                print('    t[s]  grav[deg]  psi0[deg]    zk[deg]  diff[deg]  gz[dps] zkrate[dps] off[deg] zkHz imuHz ins pf')
            self.n_print += 1
            ok = h['zk_hdg_ok']
            zk = f'{h["th_zk"] * R2D:9.2f}' if ok else '      ---'
            df = f'{h["diff"]:9.2f}' if ok else '      ---'
            zr = f'{h["rate_zk"] * R2D:10.2f}' if ok else '       ---'
            off = f'{h["offaxis"]:7.2f}' if ok else '    ---'
            flag = ''
            if ok and (abs(h['diff']) > args.warn_diff or h['offaxis'] > args.warn_off):
                flag = '  !!' + (' DIFF' if abs(h['diff']) > args.warn_diff else '') + \
                       (' OFFAXIS' if h['offaxis'] > args.warn_off else '')
            print(f'{t:8.1f} {h["th_grav"] * R2D:10.2f} {h["psi"] * R2D:10.2f} {zk:>10} {df:>10} {gz * R2D:8.2f} '
                  f'{zr:>11} {off:>8} {zk_hz:4d} {imu_hz:5d} {self.ins:3d} {pf:2d}{flag}', flush=True)

        def print_summary(self, t):
            while self.diffs and t - self.diffs[0][0] > 10.0:
                self.diffs.popleft()
            d = [x for _, x in self.diffs if not math.isnan(x)]
            if not d:
                print(f'--- {t:7.1f} s  last 10 s: no ZK heading yet (reference not taken / no ZK)', flush=True)
                return
            m = sum(d) / len(d)
            rms = math.sqrt(sum(x * x for x in d) / len(d))
            mx = max(d, key=abs)
            warn = '  !!' if abs(mx) > args.warn_diff else ''
            print(f'--- {t:7.1f} s  last 10 s diff (zk - grav): mean {m:+.2f}  RMS {rms:.2f}  max {mx:+.2f} deg  '
                  f'(n {len(d)}){warn}', flush=True)

        def close(self):
            try:
                self.f.flush()
                self.f.close()
            except Exception:
                pass

    # ---- keyboard ('r' = re-align) ----
    stop = threading.Event()
    tty_state = None
    if sys.stdin.isatty():
        try:
            import termios
            import tty
            tty_state = termios.tcgetattr(sys.stdin.fileno())
            tty.setcbreak(sys.stdin.fileno())
        except Exception:
            tty_state = None

    rclpy.init()
    node = Monitor()

    def keys():
        try:
            while not stop.is_set():
                r, _, _ = select.select([sys.stdin], [], [], 0.2)
                if r:
                    c = sys.stdin.read(1)
                    if c == '':
                        return
                    if c in ('r', 'R'):
                        node.realign = True
        except Exception:
            return                     # stdin not selectable (no terminal): monitor runs without the 'r' key

    threading.Thread(target=keys, daemon=True).start()
    try:
        if args.plot and os.environ.get('DISPLAY'):
            import matplotlib.pyplot as plt
            from rclpy.executors import SingleThreadedExecutor
            ex = SingleThreadedExecutor()
            ex.add_node(node)
            threading.Thread(target=ex.spin, daemon=True).start()
            plt.ion()
            fig, (a1, a2) = plt.subplots(2, 1, sharex=True)
            while plt.fignum_exists(fig.number):
                buf = list(node.plot_buf)
                if buf:
                    tt = [b[0] for b in buf]
                    a1.cla()
                    a1.plot(tt, [b[1] for b in buf], label='Xsens gravity')
                    a1.plot(tt, [b[2] for b in buf], label='Xsens psi0')
                    a1.plot(tt, [b[3] for b in buf], label='ZK')
                    a1.set_ylabel('heading (deg)')
                    a1.legend(loc='upper left')
                    a2.cla()
                    a2.plot(tt, [b[4] for b in buf])
                    for y in (-args.warn_diff, args.warn_diff):
                        a2.axhline(y, ls='--', c='r')
                    a2.set_ylabel('ZK - grav (deg)')
                    a2.set_xlabel('t (s)')
                plt.pause(0.5)
        else:
            if args.plot:
                print('[hm] --plot ignored: no DISPLAY (SSH). Text output only.')
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        node.close()
        if tty_state is not None:
            import termios
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, tty_state)
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.try_shutdown()
        print(f'\n[hm] stopped. CSV: {csv_path}')


def main():
    p = argparse.ArgumentParser(description='Live ZeroKey vs Xsens heading monitor (read-only; INS2v2 math).')
    p.add_argument('--plot', action='store_true', help='matplotlib live plot (needs a display)')
    p.add_argument('--still', type=float, default=2.0, help='still time before the reference [s] (default 2.0)')
    p.add_argument('--warn-diff', type=float, default=5.0, help='flag |ZK - gravity heading| above this [deg]')
    p.add_argument('--warn-off', type=float, default=20.0, help='flag ZK off-axis attitude change above this [deg]')
    args = p.parse_args()
    run_live(args)


if __name__ == '__main__':
    main()
