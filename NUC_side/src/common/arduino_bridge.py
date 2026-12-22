import rclpy
from rclpy.node import Node
# 🛑 Import Point instead of Twist.
from geometry_msgs.msg import Point
import serial
import sys

# --- [tbh_mc phase 3a] config from ../../config/robot.yaml; fallback = old hard-coded values ---
import os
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

        # 🛑 Subscribe to '/motor_pwm'; the message type is Point.
        self.create_subscription(Point, '/motor_pwm', self.callback, 10)
        self.get_logger().info("Waiting for /motor_pwm")

    def callback(self, msg):
        # Receive the PWM values exactly as already computed upstream (Simulink / heading_hold / zk_diag).
        left_pwm = int(msg.x)
        right_pwm = int(msg.y)

        # Forward straight to the Arduino
        self.ser.write(f"{left_pwm},{right_pwm}\n".encode())
        # self.get_logger().info(f'L: {left_pwm}, R: {right_pwm}') # keep commented out: too much log output

def main():
    rclpy.init()
    node = SimulinkBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.ser.write(f"1500,1500\n".encode())
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()