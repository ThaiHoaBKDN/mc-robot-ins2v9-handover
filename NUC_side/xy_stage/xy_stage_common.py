#!/usr/bin/env python3
"""Shared helpers for the Zaber XY stage bring-up scripts (no motion in this module).

- Stable default port: the FTDI FT232R USB-RS232 adapter (by-id link), not /dev/ttyUSB0
  (on this NUC /dev/ttyUSB0 is the Xsens MTi and /dev/ttyACM0 is the Arduino).
- Refuses to open a port that resolves to the Xsens or Arduino device.
- Keeps the zaber-motion device DB store inside ~/tbh_mc/xy_stage/.zaber_db.
"""
import os
import time

from zaber_motion import Library, Units
from zaber_motion.ascii import Connection

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
DB_DIR = os.path.join(HERE, ".zaber_db")
LOG_DIR = os.path.join(REPO, "logs", "xy_stage")

DEFAULT_PORT = "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_<SERIAL>-if00-port0"
BAUD = 115200
BY_ID = "/dev/serial/by-id"
FORBIDDEN_TAGS = ("Xsens", "Arduino")   # robot devices that must never be opened by these scripts

TRAVEL_MIN_MM = 0.0
TRAVEL_MAX_MM = 101.6

MM = Units.LENGTH_MILLIMETRES
MMPS = Units.VELOCITY_MILLIMETRES_PER_SECOND
MMPS2 = Units.ACCELERATION_MILLIMETRES_PER_SECOND_SQUARED


def check_port(port):
    """Raise if the port resolves to a forbidden (robot) device."""
    real = os.path.realpath(port)
    if not os.path.exists(real):
        raise SystemExit(f"port {port} does not exist")
    if os.path.isdir(BY_ID):
        for name in os.listdir(BY_ID):
            if os.path.realpath(os.path.join(BY_ID, name)) == real and any(t in name for t in FORBIDDEN_TAGS):
                raise SystemExit(f"refusing to open {port} -> {real}: it is {name}")
    return real


def open_connection(port):
    """Open the Zaber chain with the local device DB store and alerts enabled."""
    check_port(port)
    os.makedirs(DB_DIR, exist_ok=True)
    Library.enable_device_db_store(DB_DIR)
    conn = Connection.open_serial_port(port, baud_rate=BAUD, exclusive=True)
    conn.enable_alerts()
    return conn


def stamp():
    return time.strftime("%Y%m%d_%H%M%S")


def flags_str(flags):
    return " ".join(sorted(flags))
