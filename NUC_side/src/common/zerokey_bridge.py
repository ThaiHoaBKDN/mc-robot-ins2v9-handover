#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

# 🛑 Message imports for position (Point), orientation (Quaternion) and velocity (Twist) as separate topics
from geometry_msgs.msg import PointStamped, QuaternionStamped, TwistStamped
# 🛑 [added] Standard message imports for the remaining fields (Timestamp, Seq, Flag, ...)
from std_msgs.msg import String, Int32

import requests
import urllib3
import json
import time  
from signalrcore.hub_connection_builder import HubConnectionBuilder

# Suppress the insecure-request (self-signed TLS) warning
urllib3.disable_warnings(urllib3.exceptions.InsecureRequestWarning)

# --- [tbh_mc phase 3a] config from ../../config/{robot,secrets}.yaml; fallback = old hard-coded values ---
import os
import sys
_CFG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'config')

def _cfg_section(fname, section):
    path = os.path.normpath(os.path.join(_CFG_DIR, fname))
    try:
        import yaml
        with open(path) as f:
            d = (yaml.safe_load(f) or {}).get(section) or {}
        print(f"[config] loaded {path} [{section}]", file=sys.stderr)
        return d
    except Exception as e:
        print(f"[config] WARNING: cannot read {path} [{section}] ({e}) -> using built-in defaults", file=sys.stderr)
        return {}

def _cfg_get(d, key, default):
    if key not in d:
        print(f"[config] WARNING: '{key}' missing -> default {default if not key.startswith('auth') else '***'}", file=sys.stderr)
    return d.get(key, default)

_zk = _cfg_section('robot.yaml', 'zerokey')
_sec = _cfg_section('secrets.yaml', 'zerokey_ecd')
# --- end config ---

ECD_IP = str(_cfg_get(_zk, 'ecd_ip', "<ECD_IP>"))
#ECD_IP = "<ECD_IP_ALT>"
API_URL = f"http://{ECD_IP}:{int(_cfg_get(_zk, 'rest_port', 5000))}/v3/"
HUB_URL = f"http://{ECD_IP}:{int(_cfg_get(_zk, 'hub_port', 33001))}/hubs/eventHub"

# 🎯 MAC address of the mobile node to track
TARGET_MAC = str(_cfg_get(_zk, 'target_mac', "<TAG_MAC>"))
# TARGET_MAC = "<TAG_MAC_ALT>"

CREDENTIALS = {
    "grant_type": "client_credentials",
    "auth_id": str(_cfg_get(_sec, 'auth_id', "<see config/secrets.yaml on the NUC>")),
    "auth_secret": str(_cfg_get(_sec, 'auth_secret', "<see config/secrets.yaml on the NUC>"))
}

class ZeroKeySignalRBridge(Node):
    def __init__(self):
        super().__init__('zerokey_signalr_bridge')
        
        # 💡 [original] Position, Orientation, Vel publishers
        self.pos_pub_ = self.create_publisher(PointStamped, '/zerokey/position', 10)
        self.ori_pub_ = self.create_publisher(QuaternionStamped, '/zerokey/orientation', 10)
        self.vel_pub_ = self.create_publisher(TwistStamped, '/zerokey/vel', 10)

        # 💡 [added] Publishers for the remaining fields (for rosbag recording)
        self.timestamp_pub_ = self.create_publisher(String, '/zerokey/timestamp', 10)
        self.seq_pub_ = self.create_publisher(Int32, '/zerokey/seq', 10)
        self.ins_pub_ = self.create_publisher(Int32, '/zerokey/ins_seq', 10)
        self.flag_pub_ = self.create_publisher(Int32, '/zerokey/flag', 10)
        self.ins_state_pub_ = self.create_publisher(Int32, '/zerokey/ins_state', 10)
        self.us_state_pub_ = self.create_publisher(Int32, '/zerokey/us_state', 10)
        
        self.first_message_printed = False

        # Authenticate and get the Endpoint ID
        self.endpoint_id = self.authenticate_and_get_endpoint()
        if not self.endpoint_id:
            self.get_logger().error("❌ Failed to get Endpoint ID. Stopping the node.")
            return
            
        # Set up the SignalR EventHub connection
        self.get_logger().info("🌐 Connecting to SignalR EventHub...")
        self.hub_connection = HubConnectionBuilder()\
            .with_url(HUB_URL, options={
                "access_token_factory": lambda: self.endpoint_id,
                "verify_ssl": False
            })\
            .build()
            
        self.hub_connection.on_open(lambda: self.get_logger().info("✅ ZeroKey hub connection open"))
        self.hub_connection.on_close(lambda: self.get_logger().warn("⚠️ ZeroKey hub connection closed"))
        self.hub_connection.on("Event", self.on_event)
        
        self.hub_connection.start()

    def authenticate_and_get_endpoint(self):
        try:
            self.get_logger().info("🔑 1. Logging in to ECD and requesting token...")
            headers = {"Content-Type": "application/json"}
            token_resp = requests.post(API_URL + "auth/token", headers=headers, json=CREDENTIALS, verify=False, timeout=5)
            token_resp.raise_for_status()
            auth_token = token_resp.json()["access_token"]
            self.get_logger().info("✅ Token received")

            self.get_logger().info("📡 2. Creating event Endpoint ID...")
            headers = {
                "Content-Type": "application/json",
                "Authorization": "Bearer " + auth_token
            }
            body = {
                "QualityOfService": {
                    "MaxUpdateRate": 20,
                    "MaxThroughput": 10240,
                    "AutotuneConnectionParameters": False
                },
                "Mode": "read",
                "Filters": [{"FilterTemplate": "all"}]
            }
            endpoint_resp = requests.post(API_URL + "events/connections", headers=headers, json=body, verify=False, timeout=5)
            endpoint_resp.raise_for_status()
            endpoint_id = endpoint_resp.json()["EndpointID"]
            
            self.get_logger().info(f"✅ Endpoint ID received [{endpoint_id}]")
            return endpoint_id
            
        except Exception as e:
            self.get_logger().error(f"Authentication error (check the ECD IP address): {e}")
            return None

    def on_event(self, msg):
        try:
            data = msg[0] if isinstance(msg, list) else msg
            if isinstance(data, str):
                data = json.loads(data)
                
            current_mac = data.get('Source', {}).get('MAC', '')
            
            if current_mac != TARGET_MAC:
                return 
                
            if data.get("Category") == "POSITION" and data.get("Type") == "LOCATION_RAW_UPDATE":
                content = data.get("Content", {})
                
                # Parse the data
                timestamp = data.get("Timestamp", "")
                seq = content.get("Sequence", 0)
                ins = content.get("InsSequence", 0)
                pos = content.get("Position", [0.0, 0.0, 0.0])
                vel = content.get("Velocity", [0.0, 0.0, 0.0])
                rot = content.get("Orientation", [1.0, 0.0, 0.0, 0.0])
                flag = content.get("Flag", 0)
                ins_state = content.get("InsState", 0)
                us_state = content.get("UsState", 0)
                
                pos_str = f"{pos[0]:.5f},{pos[1]:.5f},{pos[2]:.5f}"
                vel_str = f"{vel[0]:.5f},{vel[1]:.5f},{vel[2]:.5f}"
                rot_str = f"{rot[0]:.5f},{rot[1]:.5f},{rot[2]:.5f},{rot[3]:.5f}"
                flag_str = f"{flag:02d}"
                pf_str = f"{ins_state}{us_state}"
                
                simulated_ts = int(time.time() * 1000000) % 100000000
                
                log_string = f"[{timestamp}] |I| rf_cmd_update_position: Node: {current_mac} seq: {seq} ins: {ins} pos: {pos_str} vel: {vel_str} rot: {rot_str} flag: {flag_str} pf: {pf_str} ts: {simulated_ts}"
                print(log_string)
                
                current_ros_time = self.get_clock().now().to_msg()
                
                # --- [A] Publish ROS 2 PointStamped (position only) ---
                pos_msg = PointStamped()
                pos_msg.header.stamp = current_ros_time
                pos_msg.header.frame_id = "zerokey_map"
                pos_msg.point.x = float(pos[0])
                pos_msg.point.y = float(pos[1])
                pos_msg.point.z = float(pos[2])
                self.pos_pub_.publish(pos_msg)
                
                # --- [B] Publish ROS 2 QuaternionStamped (orientation only) ---
                ori_msg = QuaternionStamped()
                ori_msg.header.stamp = current_ros_time
                ori_msg.header.frame_id = "zerokey_map"
                if len(rot) >= 4:
                    ori_msg.quaternion.w = float(rot[0])
                    ori_msg.quaternion.x = float(rot[1])
                    ori_msg.quaternion.y = float(rot[2])
                    ori_msg.quaternion.z = float(rot[3])
                self.ori_pub_.publish(ori_msg)
                
                # --- [C] Publish ROS 2 TwistStamped (velocity) ---
                vel_msg = TwistStamped()
                vel_msg.header.stamp = current_ros_time
                vel_msg.header.frame_id = "zerokey_map"
                vel_msg.twist.linear.x = float(vel[0])
                vel_msg.twist.linear.y = float(vel[1])
                vel_msg.twist.linear.z = float(vel[2])
                self.vel_pub_.publish(vel_msg)

                # --- [D] Publish the additional fields (for rosbag recording) ---
                msg_timestamp = String()
                msg_timestamp.data = str(timestamp)
                self.timestamp_pub_.publish(msg_timestamp)

                msg_seq = Int32()
                msg_seq.data = int(seq)
                self.seq_pub_.publish(msg_seq)

                msg_ins = Int32()
                msg_ins.data = int(ins)
                self.ins_pub_.publish(msg_ins)

                msg_flag = Int32()
                msg_flag.data = int(flag)
                self.flag_pub_.publish(msg_flag)

                msg_ins_state = Int32()
                msg_ins_state.data = int(ins_state)
                self.ins_state_pub_.publish(msg_ins_state)

                msg_us_state = Int32()
                msg_us_state.data = int(us_state)
                self.us_state_pub_.publish(msg_us_state)

        except Exception as e:
            pass 

def main(args=None):
    rclpy.init(args=args)
    node = ZeroKeySignalRBridge()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if hasattr(node, 'hub_connection'):
            node.hub_connection.stop()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()