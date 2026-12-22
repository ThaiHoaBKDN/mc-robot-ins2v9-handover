#!/usr/bin/env python3
"""
Live trajectory plot of the Z and X position from the ZeroKey SignalR EventHub.
(ZX plane: horizontal axis = X, vertical axis = Z)
Runs standalone without ROS 2 (reuses only the auth/receive logic of src/common/zerokey_bridge.py).

Usage:
    python3 zk_live_plot.py
    python3 zk_live_plot.py --ip <ECD_IP> --mac <TAG_MAC> --max-points 0 --csv traj.csv
      (--max-points 0 keeps the whole trajectory)
"""
import argparse
import collections
import json
import threading

import requests
import urllib3
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from signalrcore.hub_connection_builder import HubConnectionBuilder

urllib3.disable_warnings(urllib3.exceptions.InsecureRequestWarning)

# --- [tbh_mc phase 3a] ECD_IP from ../config/robot.yaml; fallback = old hard-coded value ---
def _cfg_ecd_ip(default):
    import os, sys
    path = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'robot.yaml'))
    try:
        import yaml
        with open(path) as f:
            return str(((yaml.safe_load(f) or {}).get('zerokey') or {})['ecd_ip'])
    except Exception as e:
        print(f"[config] WARNING: ecd_ip not read from {path} ({e!r}) -> using {default}", file=sys.stderr)
        return default
DEFAULT_IP = _cfg_ecd_ip("<ECD_IP>")   # --ip still overrides
# --- end config ---
DEFAULT_MAC = "<TAG_MAC>"

CREDENTIALS = {
    "grant_type": "client_credentials",
    "auth_id": "<see config/secrets.yaml on the NUC>",
    "auth_secret": "<see config/secrets.yaml on the NUC>",
}


def authenticate_and_get_endpoint(api_url):
    """ECD login → token → create event Endpoint ID."""
    print("🔑 1. Logging in to ECD and requesting token...")
    resp = requests.post(
        api_url + "auth/token",
        headers={"Content-Type": "application/json"},
        json=CREDENTIALS, verify=False, timeout=5,
    )
    resp.raise_for_status()
    auth_token = resp.json()["access_token"]
    print("✅ Token received")

    print("📡 2. Creating event Endpoint ID...")
    body = {
        "QualityOfService": {
            "MaxUpdateRate": 20,
            "MaxThroughput": 10240,
            "AutotuneConnectionParameters": False,
        },
        "Mode": "read",
        "Filters": [{"FilterTemplate": "all"}],
    }
    resp = requests.post(
        api_url + "events/connections",
        headers={"Content-Type": "application/json",
                 "Authorization": "Bearer " + auth_token},
        json=body, verify=False, timeout=5,
    )
    resp.raise_for_status()
    endpoint_id = resp.json()["EndpointID"]
    print(f"✅ Endpoint ID received [{endpoint_id}]")
    return endpoint_id


class ZXTrajectoryReceiver:
    """Take only Position Z, X of TARGET_MAC from SignalR events and append them to a buffer."""

    def __init__(self, hub_url, target_mac, endpoint_id, max_points=0, csv_path=None):
        self.target_mac = target_mac
        maxlen = max_points if max_points > 0 else None
        self.z_data = collections.deque(maxlen=maxlen)
        self.x_data = collections.deque(maxlen=maxlen)
        self.lock = threading.Lock()        # guards SignalR receive thread ↔ GUI thread
        self.count = 0

        self.csv_file = open(csv_path, "w", buffering=1) if csv_path else None
        if self.csv_file:
            self.csv_file.write("seq,z,x\n")

        self.hub_connection = (
            HubConnectionBuilder()
            .with_url(hub_url, options={
                "access_token_factory": lambda: endpoint_id,
                "verify_ssl": False,
            })
            .build()
        )
        self.hub_connection.on_open(lambda: print("✅ ZeroKey hub connection open"))
        self.hub_connection.on_close(lambda: print("⚠️ ZeroKey hub connection closed"))
        self.hub_connection.on("Event", self.on_event)

    def start(self):
        print("🌐 Connecting to SignalR EventHub...")
        self.hub_connection.start()

    def stop(self):
        try:
            self.hub_connection.stop()
        except Exception:
            pass
        if self.csv_file:
            self.csv_file.close()

    def on_event(self, msg):
        try:
            data = msg[0] if isinstance(msg, list) else msg
            if isinstance(data, str):
                data = json.loads(data)

            if data.get("Source", {}).get("MAC", "") != self.target_mac:
                return
            if data.get("Category") != "POSITION" or data.get("Type") != "LOCATION_RAW_UPDATE":
                return

            content = data.get("Content", {})
            pos = content.get("Position", [0.0, 0.0, 0.0])
            seq = content.get("Sequence", 0)

            z, x = float(pos[2]), float(pos[0])   # 🎯 use only Z, X

            with self.lock:
                self.z_data.append(z)
                self.x_data.append(x)
                self.count += 1

            print(f"seq: {seq}  z: {z:+.5f}  x: {x:+.5f}")
            if self.csv_file:
                self.csv_file.write(f"{seq},{z:.5f},{x:.5f}\n")

        except Exception as e:
            print(f"[parse error] {e}")

    def snapshot(self):
        """Thread-safe copy of the current buffer for plotting."""
        with self.lock:
            return list(self.x_data), list(self.z_data), self.count


def update_plot(frame, receiver, ax, line, head, start_pt):
    xs, zs, total = receiver.snapshot()
    if not xs:
        return line, head, start_pt

    line.set_data(xs, zs)               # trajectory so far
    head.set_data([xs[-1]], [zs[-1]])   # current position
    start_pt.set_data([xs[0]], [zs[0]]) # start position

    min_x, max_x = min(xs), max(xs)
    min_z, max_z = min(zs), max(zs)
    if max_x - min_x < 0.1:
        min_x -= 1.0; max_x += 1.0
    if max_z - min_z < 0.1:
        min_z -= 1.0; max_z += 1.0
    ax.set_xlim(min_x - 1.0, max_x + 1.0)
    ax.set_ylim(min_z - 1.0, max_z + 1.0)

    ax.set_title(f"ZeroKey Real-Time ZX Trajectory\n"
                 f"points: {total}   now: ({xs[-1]:+.3f}, {zs[-1]:+.3f}) m")
    return line, head, start_pt


def main():
    parser = argparse.ArgumentParser(description="ZeroKey position Z/X live trajectory plot")
    parser.add_argument("--ip", default=DEFAULT_IP, help="ECD IP address")
    parser.add_argument("--mac", default=DEFAULT_MAC, help="MAC of the mobile node to track")
    parser.add_argument("--max-points", type=int, default=0,
                        help="number of most recent points kept on screen (0 = unlimited, default)")
    parser.add_argument("--interval", type=int, default=100, help="plot refresh period (ms)")
    parser.add_argument("--csv", default=None, help="CSV path to save Z/X (optional)")
    args = parser.parse_args()

    api_url = f"http://{args.ip}:5000/v3/"
    hub_url = f"http://{args.ip}:33001/hubs/eventHub"

    try:
        endpoint_id = authenticate_and_get_endpoint(api_url)
    except Exception as e:
        print(f"❌ Authentication error (check the ECD IP address): {e}")
        return

    receiver = ZXTrajectoryReceiver(hub_url, args.mac, endpoint_id,
                                   max_points=args.max_points, csv_path=args.csv)
    receiver.start()

    fig, ax = plt.subplots(figsize=(8, 6))
    line, = ax.plot([], [], 'b-', linewidth=1.2, alpha=0.8, label='trajectory')
    head, = ax.plot([], [], 'ro', markersize=8, label='current')
    start_pt, = ax.plot([], [], 'g^', markersize=9, label='start')

    ax.set_xlabel("X Position (m)")
    ax.set_ylabel("Z Position (m)")
    ax.set_title("ZeroKey Real-Time ZX Trajectory\nWaiting for data...")
    ax.grid(True, linestyle='--', alpha=0.6)
    ax.set_aspect('equal', adjustable='datalim')
    ax.legend(loc='upper right')

    ani = FuncAnimation(fig, update_plot,
                        fargs=(receiver, ax, line, head, start_pt),
                        interval=args.interval, cache_frame_data=False)

    try:
        plt.show()   # blocks until the window is closed
    except KeyboardInterrupt:
        pass
    finally:
        print("Shutting down...")
        receiver.stop()


if __name__ == "__main__":
    main()
