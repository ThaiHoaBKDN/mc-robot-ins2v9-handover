#!/usr/bin/env python3
"""
Deadband (breakaway) test for the left/right tracks.

Sends "L,R\n" to the Arduino (auto mode) and slowly ramps ONE track at a time.
Press Enter as soon as the track starts to move -> the current offset is recorded.
Ctrl+C at any time -> both motors are set to neutral (1500).

Before running:
  - stop simulink_bridge (it holds /dev/ttyACM0)
  - RC: CH5 = auto (down), CH6 kill = OFF (run position), keep a hand on the kill switch
"""
import serial
import sys
import threading
import time

# --- [tbh_mc phase 3a.1] port/baud from ../config/robot.yaml; fallback = old hard-coded values ---
import os
def _cfg_arduino():
    path = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'robot.yaml'))
    try:
        import yaml
        with open(path) as f:
            d = (yaml.safe_load(f) or {}).get('arduino') or {}
        print(f"[config] loaded {path} [arduino]", file=sys.stderr)
    except Exception as e:
        print(f"[config] WARNING: cannot read {path} ({e}) -> using built-in defaults", file=sys.stderr)
        d = {}
    for k, v in (('port', '/dev/ttyACM0'), ('baud', 115200)):
        if k not in d:
            print(f"[config] WARNING: arduino.{k} missing -> default {v}", file=sys.stderr)
            d[k] = v
    return str(d['port']), int(d['baud'])
# --- end config ---

PORT, BAUD = _cfg_arduino()
NEUTRAL   = 1500
STEP      = 5       # [count] increase per step
STEP_TIME = 1.0     # [s] hold time per step
MAX_OFF   = 150     # [count] give up above this offset
RATE      = 0.05    # [s] send period (20 Hz)

# (name, function offset -> (left_pwm, right_pwm))
# Right motor is mounted mirrored: forward = 1500 - d
TESTS = [
    ('L forward', lambda d: (NEUTRAL + d, NEUTRAL)),
    ('L reverse', lambda d: (NEUTRAL - d, NEUTRAL)),
    ('R forward', lambda d: (NEUTRAL, NEUTRAL - d)),
    ('R reverse', lambda d: (NEUTRAL, NEUTRAL + d)),
]


def send(ser, left, right):
    ser.write(f'{int(left)},{int(right)}\n'.encode())


def hold(ser, left, right, seconds):
    t_end = time.time() + seconds
    while time.time() < t_end:
        send(ser, left, right)
        time.sleep(RATE)


def run_test(ser, name, cmd):
    moved = threading.Event()
    threading.Thread(target=lambda: (input(), moved.set()), daemon=True).start()

    print(f'\n[{name}] ramping... press Enter when the track STARTS to move')
    for d in range(0, MAX_OFF + 1, STEP):
        left, right = cmd(d)
        print(f'  offset = {d:3d}   (L={left}, R={right})')
        t_end = time.time() + STEP_TIME
        while time.time() < t_end and not moved.is_set():
            send(ser, left, right)
            time.sleep(RATE)
        if moved.is_set():
            hold(ser, NEUTRAL, NEUTRAL, 2.0)       # stop and let it settle
            print(f'  -> breakaway at offset {d}')
            return d

    hold(ser, NEUTRAL, NEUTRAL, 2.0)
    print(f'  -> no movement up to {MAX_OFF}')
    return None


def main():
    ser = serial.Serial(PORT, BAUD)
    time.sleep(2)                       # Arduino resets when the port opens
    hold(ser, NEUTRAL, NEUTRAL, 1.0)

    results = {}
    try:
        for name, cmd in TESTS:
            input(f'\nReady for [{name}]? Press Enter to start (Ctrl+C to quit)')
            results[name] = run_test(ser, name, cmd)
    except KeyboardInterrupt:
        print('\nInterrupted.')
    finally:
        for _ in range(10):
            send(ser, NEUTRAL, NEUTRAL)
            time.sleep(RATE)
        ser.close()

    print('\n===== Breakaway offsets [count] =====')
    for name, d in results.items():
        print(f'  {name:10s}: {d}')


if __name__ == '__main__':
    sys.exit(main())