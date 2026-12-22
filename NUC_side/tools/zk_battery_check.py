#!/usr/bin/env python3
import requests
import urllib3
import json

# Suppress the insecure-request warning (local server)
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
ECD_IP = _cfg_ecd_ip("<ECD_IP>")
# --- end config ---
API_BASE_URL = f"http://{ECD_IP}:5000/v3/"

CREDENTIALS = {
    "grant_type": "client_credentials",
    "auth_id": "<see config/secrets.yaml on the NUC>",
    "auth_secret": "<see config/secrets.yaml on the NUC>"
}

def get_auth_token():
    print("🔑 1. Logging in to ECD and requesting token...")
    headers = {"Content-Type": "application/json"}
    try:
        response = requests.post(API_BASE_URL + "auth/token", headers=headers, json=CREDENTIALS, verify=False, timeout=5)
        response.raise_for_status()
        return response.json()["access_token"]
    except Exception as e:
        print(f"❌ Token request failed: {e}")
        return None

def check_all_devices_battery(token):
    print("📡 2. Requesting info for all devices (incl. battery)...\n")
    headers = {
        "Content-Type": "application/json",
        "Authorization": f"Bearer {token}"  
    }
    
    try:
        # Call the GET /v3/devices endpoint
        response = requests.get(API_BASE_URL + "devices", headers=headers, verify=False, timeout=5)
        response.raise_for_status()
        devices_data = response.json()
        
        print("==========================================")
        print("🔋 ZeroKey Device Battery Status")
        print("==========================================")
        
        # Walk the returned list and pick out only the fields we need.
        for device in devices_data:
            mac_address = device.get("DeviceID", "Unknown")
            device_type = device.get("DeviceType", "Unknown").upper()
            
            # BatteryLevel comes as a fraction (e.g. 0.85); multiply by 100 for %.
            battery_raw = device.get("BatteryLevel")
            if battery_raw is not None:
                battery_percent = int(battery_raw * 100)
                
                # Status icon by remaining charge
                status_icon = "🟢" if battery_percent > 40 else ("🟡" if battery_percent > 15 else "🔴")
                print(f"{status_icon} [{device_type}] MAC: {mac_address} | Battery: {battery_percent}%")
            else:
                print(f"⚪ [{device_type}] MAC: {mac_address} | Battery: N/A (no data)")
                
        print("==========================================\n")
            
    except Exception as e:
        print(f"❌ Device info request failed: {e}")

def main():
    token = get_auth_token()
    if token:
        check_all_devices_battery(token)

if __name__ == '__main__':
    main()