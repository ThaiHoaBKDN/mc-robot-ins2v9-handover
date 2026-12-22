#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
heading_hold.py — Drive the robot forward/backward along X while HOLDING HEADING with the Xsens IMU
(ZeroKey is not used for control), to record ZeroKey/LOGV data with repeatable motion.

Default scenario:
  still 45 s  ->  [forward 6 s, pause 3 s, backward 6 s, pause 3 s] x 2  ->  still 30 s
While driving: V is fixed (scale -0.5..0.5 as in calc_pwm_v2/Arduino), W comes from the PI-D heading controller.

Requirements:
  - Xsens terminal (/imu/data) and arduino_bridge.py (/motor_pwm -> Arduino) are running. Simulink OFF.
  - CH5 = AUTO (switch down), hand always on the CH6 kill switch.
  - Place the robot in the heading to hold (horizontal, along X) before starting.

Examples:
  python3 heading_hold.py                                 # defaults
  python3 heading_hold.py --v 0.15 --legs 4 --leg-time 5
  python3 heading_hold.py --leg-dist 0.8                  # end each leg by ZeroKey distance (if ZeroKey data available)
  python3 heading_hold.py --steer-sign auto               # re-measure steering sign (default = 1, measured 2026-11-09)
  Default gains kp=0.015 ki=0.006 kd=0.003 were tested on the robot 2026-11-09 (heading error < 2° at V=±0.15).
  python3 heading_hold.py --dry-run                       # no PWM sent, only prints heading to check the IMU
"""
import argparse
import csv
import math
import os
import sys
import threading
import time


# ----------------------------------------------------------------------------
# Allocation — identical to allocate() in the Arduino firmware / calc_pwm_v2 (adjust parameters if Simulink differs)
# ----------------------------------------------------------------------------
def constrain(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def allocate(V, W, P=400.0, db=47.0, eps=20.0, turncap=1.0, neutral=1500):
    Pe = P - db
    v = constrain(V / 0.5, -1.0, 1.0)
    w = constrain(W / 0.5, -1.0, 1.0)
    T, S = v * Pe, w * Pe
    S = constrain(S, -turncap * Pe, turncap * Pe)
    T = constrain(T, -(Pe - abs(S)), Pe - abs(S))
    L, R = T - S, T + S
    L += db * constrain(L / eps, -1.0, 1.0)
    R += db * constrain(R / eps, -1.0, 1.0)
    return int(constrain(int(neutral + L), 1100, 1900)), int(constrain(int(neutral - R), 1100, 1900))


def wrap(a):
    """Wrap angle to (-180, 180] degrees."""
    return (a + 180.0) % 360.0 - 180.0


# ----------------------------------------------------------------------------
# Heading estimate on the wall: complementary filter (gyro z + gravity)
#   theta = angle from "up" (opposite to gravity) to the robot forward axis, measured in the wall plane [deg]
#   theta ≈ ±90°  -> robot horizontal;  theta ≈ 0° -> nose pointing up;  dtheta/dt = gyro_z
# ----------------------------------------------------------------------------
class HeadingEstimator:
    def __init__(self, fwd_axis_deg=90.0, tau=1.0):
        self.fwd = fwd_axis_deg      # robot forward-axis angle in the IMU x-y plane (IMU y axis = 90°)
        self.tau = tau               # time constant for trusting gravity [s]
        self.theta = None
        self.bias = 0.0              # bias gyro z [deg/s]
        self.ax = self.ay = None

    def theta_acc(self):
        up = math.degrees(math.atan2(self.ay, self.ax))
        return wrap(self.fwd - up)

    def update(self, ax, ay, gz_dps, dt):
        k = min(1.0, dt / 0.3)       # low-pass the accelerometer (~0.3 s) to reduce track vibration
        self.ax = ax if self.ax is None else self.ax + k * (ax - self.ax)
        self.ay = ay if self.ay is None else self.ay + k * (ay - self.ay)
        if math.hypot(self.ax, self.ay) < 3.0:   # gravity not in the wall plane?
            return self.theta
        ta = self.theta_acc()
        if self.theta is None:
            self.theta = ta
            return self.theta
        pred = self.theta + (gz_dps - self.bias) * dt
        self.theta = wrap(pred + (dt / self.tau) * wrap(ta - pred))
        return self.theta


# ----------------------------------------------------------------------------
# PI-D heading controller:  W = s * (Kp*e + Ki*∫e - Kd*r)
#   e = theta_ref - theta [deg],  r = yaw rate [deg/s],  s = steering sign (+1/-1)
# ----------------------------------------------------------------------------
class HeadingController:
    def __init__(self, kp=0.008, ki=0.003, kd=0.002, wmax=0.15, imax_deg_s=30.0):
        self.kp, self.ki, self.kd, self.wmax = kp, ki, kd, wmax
        self.imax = imax_deg_s
        self.I = 0.0
        self.sign = 1.0

    def reset(self):
        self.I = 0.0

    def step(self, e, rate, dt, moving):
        if moving:
            self.I = constrain(self.I + e * dt, -self.imax, self.imax)
        W = self.sign * (self.kp * e + self.ki * self.I - self.kd * rate)
        return constrain(W, -self.wmax, self.wmax)


# ----------------------------------------------------------------------------
# Scenario
# ----------------------------------------------------------------------------
def build_plan(a):
    plan = [('still_start', 0.0, a.still_start)]
    if a.init_leg > 0:
        plan += [('init_leg', +a.v, a.init_leg), ('pause', 0.0, a.pause)]
    for i in range(a.legs):
        sgn = +1 if i % 2 == 0 else -1
        plan += [(f'leg{i + 1}_{"fwd" if sgn > 0 else "rev"}', sgn * a.v, a.leg_time), ('pause', 0.0, a.pause)]
    if len(plan) > 1:
        plan[-1] = ('still_end', 0.0, a.still_end)
    else:
        plan.append(('still_end', 0.0, a.still_end))
    return plan


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--v', type=float, default=0.15, help='throttle V while driving (scale -0.5..0.5; 0.2 ≈ 0.16 m/s)')
    ap.add_argument('--legs', type=int, default=4, help='number of legs (alternating forward/backward)')
    ap.add_argument('--leg-time', type=float, default=6.0, help='duration of each leg [s] (upper limit when --leg-dist is used)')
    ap.add_argument('--leg-dist', type=float, default=0.0, help='end a leg when ZeroKey reports this distance travelled [m] (0 = time only)')
    ap.add_argument('--pause', type=float, default=3.0, help='pause between legs [s]')
    ap.add_argument('--still-start', type=float, default=45.0, help='still period at start [s] (reference heading + gyro bias)')
    ap.add_argument('--still-end', type=float, default=30.0, help='still period at end [s]')
    ap.add_argument('--init-leg', type=float, default=0.0, help='INSMODE 2 initialisation forward leg before the scenario [s] (0 = skip)')
    ap.add_argument('--target-deg', type=float, default=None, help='heading to hold [deg from vertical]; default = heading during the start still period')
    ap.add_argument('--fwd-axis', type=float, default=90.0, help='robot forward-axis angle in the IMU frame (IMU y = 90)')
    ap.add_argument('--steer-sign', default='1', help="steering sign: 1 (measured 2026-11-09) | -1 | auto")
    ap.add_argument('--kp', type=float, default=0.015)
    ap.add_argument('--ki', type=float, default=0.006)
    ap.add_argument('--kd', type=float, default=0.003)
    ap.add_argument('--wmax', type=float, default=0.15, help='|W| limit of the heading controller')
    ap.add_argument('--rate', type=float, default=25.0, help='/motor_pwm publish rate [Hz] (Arduino reads ~25 Hz)')
    ap.add_argument('--abort-deg', type=float, default=25.0, help='emergency stop if heading error exceeds this [deg]')
    ap.add_argument('--x-lim', type=float, nargs=2, default=None, metavar=('XMIN', 'XMAX'),
                    help='emergency stop if ZeroKey x leaves this range [m] (only with ZeroKey data)')
    ap.add_argument('--db', type=float, default=47.0, help='deadband compensation (matches Simulink db_throttle)')
    ap.add_argument('--dry-run', action='store_true', help='do not publish /motor_pwm')
    ap.add_argument('--outroot', default='~/tbh_mc/logs/hold_logs')
    a = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
    from rclpy.executors import SingleThreadedExecutor
    from sensor_msgs.msg import Imu
    from geometry_msgs.msg import Point, PointStamped

    plan = build_plan(a)
    total = sum(p[2] for p in plan)
    outdir = os.path.expanduser(os.path.join(a.outroot, time.strftime('%Y%m%d_%H%M%S') + '_hold'))
    os.makedirs(outdir, exist_ok=True)

    class Hold(Node):
        def __init__(self):
            super().__init__('zk_heading_hold')
            self.est = HeadingEstimator(fwd_axis_deg=a.fwd_axis)
            self.ctl = HeadingController(a.kp, a.ki, a.kd, a.wmax)
            self.lock = threading.Lock()
            self.t_imu = None
            self.gz = 0.0
            self.gz_sum, self.gz_n = 0.0, 0
            self.zk = None
            self.t_zk = 0.0
            self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
            self.create_subscription(PointStamped, '/zerokey/position', self.on_zk,
                                     QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
            self.pub = None if a.dry_run else self.create_publisher(Point, '/motor_pwm', 10)

        def on_imu(self, m):
            now = time.monotonic()
            dt = 0.01 if self.t_imu is None else max(1e-3, min(0.1, now - self.t_imu))
            self.t_imu = now
            gz = math.degrees(m.angular_velocity.z)
            with self.lock:
                self.gz = gz
                self.gz_sum += gz
                self.gz_n += 1
                self.est.update(m.linear_acceleration.x, m.linear_acceleration.y, gz, dt)

        def on_zk(self, m):
            with self.lock:
                self.zk = (m.point.x, m.point.y, m.point.z)
                self.t_zk = time.monotonic()

        def send(self, L, R):
            if self.pub is not None:
                p = Point()
                p.x, p.y, p.z = float(L), float(R), 0.0
                self.pub.publish(p)

    rclpy.init()
    node = Hold()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin_th = threading.Thread(target=ex.spin, daemon=True)
    spin_th.start()

    def neutral(n=15):
        for _ in range(n):
            node.send(1500, 1500)
            time.sleep(0.02)

    f = open(os.path.join(outdir, 'hold_log.csv'), 'w', newline='')
    w = csv.writer(f)
    w.writerow(['t_wall', 't_rel', 'phase', 'V', 'W', 'theta', 'theta_acc', 'theta_ref', 'err', 'gz', 'I', 'L', 'R', 'zk_x', 'zk_y', 'zk_z'])
    ph = open(os.path.join(outdir, 'phases.txt'), 'w')
    ph.write(f'argv={" ".join(sys.argv)}\n')

    try:
        # --- input checks ---
        time.sleep(1.5)
        if node.t_imu is None or time.monotonic() - node.t_imu > 0.5:
            print('❌ No /imu/data received. Check the Xsens terminal / ROS_DOMAIN_ID.')
            return
        n_pub = node.count_publishers('/motor_pwm') - (0 if a.dry_run else 1)
        if n_pub > 0:
            print(f'❌ /motor_pwm already has {n_pub} other publisher(s) (Simulink running?). Stop it first.')
            return
        with node.lock:
            th0 = node.est.theta
        print(f'📁 Log: {outdir}')
        print(f'🧭 Current heading: {th0:+.1f}° from vertical  '
              f'({"≈ HORIZONTAL" if abs(abs(th0) - 90) < 10 else "⚠ NOT horizontal — check robot placement or --fwd-axis"})')
        print(f'📋 Scenario {total:.0f} s: ' + ' → '.join(f'{p[0]}({p[2]:.0f}s, V={p[1]:+.2f})' for p in plan))
        print('   CH5 = AUTO, hand on the kill switch. Ctrl+C stops at any time.')
        if not a.dry_run:
            input('   Press Enter to start...')

        if a.steer_sign != 'auto':
            node.ctl.sign = float(a.steer_sign)
        sign_known = a.steer_sign != 'auto'
        theta_ref = a.target_deg
        T0 = time.monotonic()
        period = 1.0 / a.rate

        for name, V, dur in plan:
            t_ph = time.monotonic()
            wall = time.strftime('%H:%M:%S')
            print(f'\n▶ {wall}  {name}  V={V:+.2f}  {dur:.0f}s')
            ph.write(f'{wall}\t{time.monotonic() - T0:7.2f}\t{name}\tV={V:+.2f}\n')
            ph.flush()
            node.ctl.reset()
            zk_start = node.zk
            sign_test = None
            if V != 0 and not sign_known:
                sign_test = dict(base=[], step=[])
            if name == 'still_start':
                with node.lock:
                    node.gz_sum, node.gz_n = 0.0, 0

            while True:
                tl = time.monotonic()
                el = tl - t_ph
                if el >= dur:
                    break
                with node.lock:
                    th, gz = node.est.theta, node.gz
                    tha = node.est.theta_acc() if node.est.ax is not None else float('nan')
                    zk, zk_age = node.zk, tl - node.t_zk
                    imu_age = tl - node.t_imu
                if imu_age > 0.3:
                    print('\n🛑 IMU lost > 0.3 s — stopping.')
                    raise KeyboardInterrupt
                r = gz - node.est.bias
                Wc = 0.0
                err = 0.0
                if V != 0 and theta_ref is not None:
                    err = wrap(theta_ref - th)
                    if abs(err) > a.abort_deg:
                        print(f'\n🛑 Heading error {err:+.1f}° > {a.abort_deg}° — stopping. '
                              f'If the error grows from the very start, the steering sign is wrong: try --steer-sign {-int(node.ctl.sign)}.')
                        raise KeyboardInterrupt
                    if sign_test is not None:
                        # auto-detect steering sign: first 1.5 s W=0, then W=+0.08 for 0.8 s
                        if el < 1.5:
                            sign_test['base'].append(r)
                            Wc = 0.0
                        elif el < 2.3:
                            if el > 1.8:
                                sign_test['step'].append(r)
                            Wc = 0.08
                        else:
                            if sign_test['base'] and sign_test['step']:
                                d = sum(sign_test['step']) / len(sign_test['step']) - sum(sign_test['base']) / len(sign_test['base'])
                                if abs(d) > 1.0:
                                    node.ctl.sign = 1.0 if d > 0 else -1.0
                                    sign_known = True
                                    print(f'   🔎 W=+0.08 changed yaw rate by {d:+.1f}°/s → steer-sign = {int(node.ctl.sign):+d} '
                                          f'(next time use --steer-sign {int(node.ctl.sign)})')
                                else:
                                    print(f'   ⚠ Could not determine steering sign (Δ={d:+.1f}°/s). Stopping; increase --v or set --steer-sign manually.')
                                    raise KeyboardInterrupt
                            sign_test = None
                            Wc = node.ctl.step(err, r, period, True)
                    else:
                        Wc = node.ctl.step(err, r, period, True)
                L, R = allocate(V, Wc, db=a.db)
                node.send(L, R)
                if a.x_lim and zk is not None and zk_age < 0.5 and not (a.x_lim[0] <= zk[0] <= a.x_lim[1]) and V != 0:
                    print(f'\n🛑 ZeroKey x={zk[0]:.2f} outside limits {a.x_lim} — stopping.')
                    raise KeyboardInterrupt
                w.writerow([f'{time.time():.3f}', f'{tl - T0:.3f}', name, V, f'{Wc:.4f}', f'{th:.2f}', f'{tha:.2f}',
                            '' if theta_ref is None else f'{theta_ref:.2f}', f'{err:.2f}', f'{gz:.2f}',
                            f'{node.ctl.I:.2f}', L, R] + (list(zk) if zk is not None and zk_age < 0.5 else ['', '', '']))
                print(f'\r   t={el:5.1f}s  θ={th:+7.1f}°  e={err:+5.1f}°  W={Wc:+.3f}  L={L} R={R}   ', end='', flush=True)
                if a.leg_dist > 0 and V != 0 and zk is not None and zk_start is not None and zk_age < 0.5:
                    if math.hypot(zk[0] - zk_start[0], zk[2] - zk_start[2]) >= a.leg_dist:
                        break
                time.sleep(max(0.0, period - (time.monotonic() - tl)))

            if name == 'still_start':
                with node.lock:
                    if node.gz_n > 50:
                        node.est.bias = node.gz_sum / node.gz_n
                    th = node.est.theta
                if theta_ref is None:
                    theta_ref = th
                print(f'\n   gyro z bias = {node.est.bias:+.3f}°/s ; held heading θ_ref = {theta_ref:+.1f}°')
                ph.write(f'theta_ref={theta_ref:.2f}\tgyro_bias={node.est.bias:.4f}\n')

        print('\n✅ Scenario finished.')
    except KeyboardInterrupt:
        print('\n⏹ Stopped.')
    finally:
        neutral(25)
        ph.write(f'{time.strftime("%H:%M:%S")}\tEND\n')
        ph.close()
        f.close()
        try:
            ex.shutdown(timeout_sec=1.0)
            spin_th.join(timeout=2.0)
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
        print(f'📁 {outdir}  (hold_log.csv, phases.txt — phase times to send to ZeroKey with the LOGV)')


if __name__ == '__main__':
    main()