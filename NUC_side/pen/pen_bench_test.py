#!/usr/bin/env python3
"""pen_bench_test.py -- DRAFT 2026-12-07. Bench test of pen_logic_node + arduino_bridge_pen + firmware WITHOUT Simulink.

Publishes at 20 Hz a synthetic mission like Simulink XY_PenCtrl does (--sim REQUIRED, = TP sim_version):
  /stage/target_pos  centre -> Line 1 (start -> WP1, must NOT be drawn)
                                v8: ramp out, line, ramp back (stage moves)   v9: held exactly at the centre
                     -> centre (turn) -> Line 2 (WP1 -> WP2, must be drawn) -> ramp back -> centre
  /motor_pwm         ALWAYS 1500,1500 (neutral). The motors never get another value from this script.
Expected pen: UP, UP (Line 1), UP, DOWN (Line 2 only), UP. The script prints the phase and the expected pen state.

RULES: never with Simulink running (two /motor_pwm publishers). Stage node (TS) OFF, otherwise the stage moves.
Run:   python3 pen_bench_test.py --sim v9    (T2 = arduino_bridge_pen.py, TP = pen_logic_node.py -p sim_version:=v9)
Offline check on the PC (no ROS):  python pen_bench_test.py --offline --sim v8|v9
"""
import sys

SIMS = ('v8', 'v9')

C = (25.4, 25.4)
RATE = 30.0                # mm/s, = setup_run.m xy_rate
DT = 0.05                  # 20 Hz


def profile(sim):
    """List of (phase, expected_pen, x, y) per 20 Hz message for Simulink version sim ('v8' / 'v9')."""
    assert sim in SIMS, sim
    out = []
    def hold(phase, pen, n, x, y):
        out.extend([(phase, pen, x, y)] * n)
    def ramp(phase, pen, x0, y0, x1, y1):
        x, y, d = x0, y0, RATE * DT
        while (x, y) != (x1, y1):
            x = x + max(-d, min(d, x1 - x)); y = y + max(-d, min(d, y1 - y))
            out.append((phase, pen, x, y))
    def line(phase, pen, n, y_line):
        # target near y_line with a small slow wobble (pen on the line, robot drives straight)
        for i in range(n):
            out.append((phase, pen, C[0] + 0.3 * ((i % 40) / 40.0), y_line + 0.2 * ((i % 20) / 20.0)))
    hold('wait (centre)', 0, 60, *C)
    if sim == 'v8':
        ramp('Line 1 entry ramp (start->WP1)', 0, *C, C[0], 35.0)
        line('Line 1 (start->WP1)', 0, 60, 35.0)
        ramp('Line 1 exit ramp', 0, C[0] + 0.3 * (59 % 40) / 40.0, 35.0 + 0.2 * (59 % 20) / 20.0, *C)
    else:
        hold('Line 1 (start->WP1, v9: stage at centre)', 0, 80, *C)
    hold('turn (centre)', 0, 60, *C)
    ramp('Line 2 entry ramp (WP1->WP2)', 1, *C, C[0], 15.0)
    line('Line 2 (WP1->WP2)', 1, 100, 15.0)
    ramp('Line 2 exit ramp', 0, C[0] + 0.3 * (99 % 40) / 40.0, 15.0 + 0.2 * (99 % 20) / 20.0, *C)
    hold('stop (centre)', 0, 60, *C)
    return out


def offline(sim):
    sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
    from pen_logic_node import PenLogic, SKIP_LINES
    lg = PenLogic(C[0], C[1], RATE, skip_lines=SKIP_LINES[sim])
    bad = []
    for i, (ph, exp, x, y) in enumerate(profile(sim)):
        t = i * DT
        lg.on_pwm(t, 1500, 1500)
        p = lg.on_target(t, x, y)
        # exit ramp: the first message of the ramp may still be DOWN (detection needs one step)
        if p != exp and not (ph == 'Line 2 exit ramp' and p == 1):
            bad.append((round(t, 2), ph, exp, p))
    n2 = sum(1 for ph, *_ in profile(sim) if ph == 'Line 2 exit ramp')
    print(f'sim {sim}: {len(profile(sim))} messages, mismatches: {len(bad)} {bad[:5]}  (Line 2 exit ramp has {n2} messages)')
    return not bad


def main(sim):
    import time
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Point
    rclpy.init()
    n = Node('pen_bench_test')
    pt = n.create_publisher(Point, '/stage/target_pos', 1)
    pm = n.create_publisher(Point, '/motor_pwm', 1)
    if n.count_publishers('/motor_pwm') > 1:
        print('ANOTHER /motor_pwm publisher exists (Simulink / zk_diag?) -> abort'); return
    print(f'bench profile sim {sim}: TP must run pen_logic_node.py with  -p sim_version:={sim}')
    time.sleep(1.0)
    last = None
    t0 = time.monotonic()
    try:
        for i, (ph, exp, x, y) in enumerate(profile(sim)):
            if ph != last:
                print(f'{time.monotonic() - t0:6.2f} s  {ph:34s} expected pen: {"DOWN" if exp else "UP"}')
                last = ph
            pm.publish(Point(x=1500.0, y=1500.0, z=0.0))
            pt.publish(Point(x=float(x), y=float(y), z=0.0))
            time.sleep(max(0.0, t0 + (i + 1) * DT - time.monotonic()))
        print('done: stop publishing -> bridge/firmware timeout -> pen UP within ~0.5 s')
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


def _sim_arg(argv):
    if '--sim' in argv and argv.index('--sim') + 1 < len(argv) and argv[argv.index('--sim') + 1] in SIMS:
        return argv[argv.index('--sim') + 1]
    print('give --sim v8 (Simulink INS2v8, Exp 7) or --sim v9 (Simulink INS2v9, Exp 8); same as TP sim_version')
    sys.exit(2)


if __name__ == '__main__':
    s = _sim_arg(sys.argv)
    if '--offline' in sys.argv:
        sys.exit(0 if offline(s) else 1)
    main(s)
