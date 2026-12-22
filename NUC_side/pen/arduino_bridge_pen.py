#!/usr/bin/env python3
"""arduino_bridge_pen.py -- DRAFT 2026-12-07, not yet run. Base: ~/tbh_mc/src/common/arduino_bridge.py (unchanged copy
of its config and motor path). Replaces arduino_bridge.py in T2 only together with mc_motor_controller_pen.ino.

Change against the base: also subscribes /pen/cmd (std_msgs/UInt8, 0 up / 1 down) and appends it to each motor line:
    "L,R,P\n"   P = 1 only if the newest /pen/cmd is 1 AND younger than PEN_TIMEOUT s, else 0.
The serial port stays owned by this one node (pen and motors on the same Arduino Mega).
The old firmware ignores the 3rd field (toInt stops at the comma), so this bridge is safe with it too.
"""
import os
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import UInt8
import serial

PEN_TIMEOUT = 0.5   # s, /pen/cmd older than this -> pen up


# --- [tbh_mc phase 3a] config from ../../config/robot.yaml; fallback = old hard-coded values ---
def _cfg_arduino():
    path = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'config', 'robot.yaml'))
    try:
        import yaml
        with open(path) as f:
            d = (yaml.safe_load(f) or {}).get('arduino') or {}
        print(f"[config] loaded {path} [arduino]", file=sys.stderr)
    except Exception as e:
        print(f"[config] WARNING: cannot read {path} ({e}) -> using built-in defaults", file=sys.stderr)
        d = {}
    for k, v in (('port', '/dev/ttyACM0'), ('baud', 115200), ('neutral', 1500)):
        if k not in d:
            print(f"[config] WARNING: arduino.{k} missing -> default {v}", file=sys.stderr)
            d[k] = v
    return str(d['port']), int(d['baud']), int(d['neutral'])
ARDUINO_PORT, ARDUINO_BAUD, ARDUINO_NEUTRAL = _cfg_arduino()
# --- end config ---


class SimulinkBridge(Node):
    def __init__(self):
        super().__init__('simulink_bridge')
        try:
            self.ser = serial.Serial(ARDUINO_PORT, ARDUINO_BAUD, timeout=0.1)
            self.get_logger().info('✅ Arduino connected')
        except Exception as e:
            self.get_logger().error(f'❌ Arduino connection failed: {e}')
            sys.exit(1)
        self.NEUTRAL = ARDUINO_NEUTRAL
        self.pen = 0
        self.pen_t = 0.0
        self.create_subscription(Point, '/motor_pwm', self.callback, 10)
        self.create_subscription(UInt8, '/pen/cmd', self.on_pen, 10)
        self.get_logger().info("Waiting for /motor_pwm (pen: /pen/cmd)")

    def on_pen(self, msg):
        self.pen = 1 if msg.data == 1 else 0
        self.pen_t = time.monotonic()

    def callback(self, msg):
        left_pwm = int(msg.x)
        right_pwm = int(msg.y)
        p = self.pen if (time.monotonic() - self.pen_t) <= PEN_TIMEOUT else 0
        self.ser.write(f"{left_pwm},{right_pwm},{p}\n".encode())


def main():
    rclpy.init()
    node = SimulinkBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.ser.write(f"{node.NEUTRAL},{node.NEUTRAL},0\n".encode())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
