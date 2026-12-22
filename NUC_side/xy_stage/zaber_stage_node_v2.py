#!/usr/bin/env python3
"""
ROS 2 node: Zaber X-LSM-E XY stage bridge (rclpy), v2 (lag fix).
Drop-in replacement for zaber_stage_node.py: same node name, topics, message types, parameters and CLI.

Subscribes
  /stage/target_pos  geometry_msgs/Point    x, y [mm]   -> newest value only, sent as move abs by the serial worker
  /stage/cmd_vel     geometry_msgs/Vector3  x, y [mm/s] -> move vel (auto stop after cmd_timeout without a new command)
  /stage/stop        std_msgs/Empty                     -> decelerate and stop
Publishes
  /stage/pos         geometry_msgs/PointStamped x, y [mm]  (publish_rate Hz), header.stamp = time of the read

Parameters: port, x_device, y_device, publish_rate, cmd_rate, cmd_deadband, cmd_timeout, home_on_start
Run:        python3 zaber_stage_node_v2.py --ros-args -p port:=/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_<SERIAL>-if00-port0
            (on the MC NUC /dev/ttyUSB0 is the Xsens MTi; always pass the Zaber by-id link)

Changes against v1 (zaber_stage_node.py)
  - /stage/target_pos subscription depth 1 (keep last). The callback only stores the newest target, so the
    sender never works through a backlog of old targets (v1: depth 10 + slow executor -> up to 0.5 s old).
  - All serial I/O runs in ONE worker thread. ROS callbacks never touch the port; they only update shared
    state under a lock (newest target, velocity command, stop request).
  - Worker cycle at cmd_rate (default 20 Hz). Per cycle, in this order of priority:
      stop request -> stop both axes;  new velocity command -> move vel;  cmd_vel watchdog -> stop;
      position mode -> move abs only for axes whose target changed by more than cmd_deadband
      (default 0.02 mm) since the last SENT value.
    The position read (both axes) is issued in the same cycle at publish_rate. Requests of one cycle are sent
    concurrently (zaber_motion async API), so the replies of both devices share one serial round trip.
  - Serial time is measured; every second an INFO line reports the serial busy fraction, moves sent,
    reads done, and targets received / used / dropped (superseded before the worker took them).

Principle
  The position servo runs inside the Zaber firmware and cannot be changed. This node only forwards
  position commands (move abs) and reads positions (get pos); the control law is PenComp in Simulink.
  X axis = robot body x_B (forward), Y axis = y_B (left).
  Hardware: 2 x X-LSM050B-E03 (50.8 mm travel). 0 = home (corner), 25.4 mm = centre, 50.8 mm = end.
  /stage/target_pos is clamped to [0, limit.max] of each axis (read at start-up); a warning is logged.
  Non-finite targets (NaN/inf) are ignored with a warning.
"""
import asyncio
import math
import os
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile
from rclpy.time import Time
from geometry_msgs.msg import Point, PointStamped, Vector3
from std_msgs.msg import Empty

from zaber_motion import Library, Units
from zaber_motion.ascii import Connection

MM = Units.LENGTH_MILLIMETRES
MMPS = Units.VELOCITY_MILLIMETRES_PER_SECOND
# Zaber device DB store kept inside ~/tbh_mc/xy_stage (not in the user home default)
DB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".zaber_db")


class ZaberStageNode(Node):
    def __init__(self):
        super().__init__("zaber_stage")
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("x_device", 1)       # chain address (after /renumber)
        self.declare_parameter("y_device", 2)
        self.declare_parameter("publish_rate", 20.0)  # Hz, position read + /stage/pos (<= cmd_rate)
        self.declare_parameter("cmd_timeout", 0.5)  # s
        self.declare_parameter("cmd_rate", 20.0)    # Hz, serial worker cycle (move rate limit)
        self.declare_parameter("cmd_deadband", 0.02)  # mm, an axis is not resent if its target changed less
        self.declare_parameter("home_on_start", True)
        p = lambda n: self.get_parameter(n).value

        os.makedirs(DB_DIR, exist_ok=True)
        Library.enable_device_db_store(DB_DIR)
        self.conn = Connection.open_serial_port(p("port"))
        self.conn.enable_alerts()
        self.conn.detect_devices()
        self.x = self.conn.get_device(p("x_device")).get_axis(1)
        self.y = self.conn.get_device(p("y_device")).get_axis(1)
        # travel limits for clamping /stage/target_pos: [0, limit.max] of each axis
        self.x_max = self.x.settings.get("limit.max", MM)
        self.y_max = self.y.settings.get("limit.max", MM)
        self.get_logger().info(f"target clamp: x [0, {self.x_max:.3f}] mm, y [0, {self.y_max:.3f}] mm")

        if p("home_on_start"):
            self.get_logger().info("Homing X/Y ...")
            self.x.home(wait_until_idle=False)
            self.y.home(wait_until_idle=False)
            self.x.wait_until_idle()
            self.y.wait_until_idle()
            self.get_logger().info("Homing done")

        self.cmd_rate = float(p("cmd_rate"))
        self.publish_rate = min(float(p("publish_rate")), self.cmd_rate)
        self.cmd_timeout = float(p("cmd_timeout"))
        self.cmd_deadband = float(p("cmd_deadband"))
        self.get_logger().info(f"serial worker: cycle {self.cmd_rate:g} Hz, read {self.publish_rate:g} Hz, "
                               f"deadband {self.cmd_deadband:g} mm")

        # ---- shared state (ROS callbacks <-> serial worker), guarded by self.lock ----
        self.lock = threading.Lock()
        self.target = None          # newest target (x, y) [mm]; None = no position command
        self.target_ver = 0         # incremented on every received target
        self.vel_new = None         # newest velocity command (vx, vy) [mm/s] not yet sent
        self.last_vel_time = None   # monotonic time of the last velocity command (None = position mode)
        self.stop_req = False
        self.n_target_rx = 0

        # ---- worker-only state ----
        self.sent = [None, None]    # last target sent over serial per axis
        self.used_ver = 0

        self.create_subscription(Point, "/stage/target_pos", self.on_target,
                                 QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1))
        self.create_subscription(Vector3, "/stage/cmd_vel", self.on_vel, 10)
        self.create_subscription(Empty, "/stage/stop", self.on_stop, 10)
        self.pub = self.create_publisher(PointStamped, "/stage/pos", 10)

        self.quit = threading.Event()
        self.worker = threading.Thread(target=self.serial_worker, name="zaber_serial", daemon=True)
        self.worker.start()

    # ---- ROS callbacks: never touch the serial port ----
    def on_target(self, msg: Point):
        if not (math.isfinite(msg.x) and math.isfinite(msg.y)):
            self.get_logger().warn(f"non-finite target ({msg.x}, {msg.y}) ignored", throttle_duration_sec=1.0)
            return
        tx = min(max(msg.x, 0.0), self.x_max)
        ty = min(max(msg.y, 0.0), self.y_max)
        if (tx, ty) != (msg.x, msg.y):
            self.get_logger().warn(f"target ({msg.x:.3f}, {msg.y:.3f}) mm clamped to ({tx:.3f}, {ty:.3f}) mm",
                                   throttle_duration_sec=1.0)
        with self.lock:
            self.target = (tx, ty)
            self.target_ver += 1
            self.n_target_rx += 1
            self.last_vel_time = None

    def on_vel(self, msg: Vector3):
        with self.lock:
            self.vel_new = (msg.x, msg.y)
            self.last_vel_time = time.monotonic()

    def on_stop(self, _msg=None):
        with self.lock:
            self.stop_req = True
            self.vel_new = None
            self.last_vel_time = None
            self.target = None      # after a stop, no motion until a new target

    # ---- serial worker ----
    def serial_worker(self):
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        period = 1.0 / self.cmd_rate
        read_period = 1.0 / self.publish_rate
        axes = (self.x, self.y)
        stats = dict(busy=0.0, moves=0, reads=0, rx=0, used=0, err=0)
        t_stats = time.monotonic()
        next_cycle = time.monotonic()
        next_read = next_cycle

        def run(coro_factories):
            """Send the requests of one cycle concurrently; return results and the serial time [s]."""
            async def gather():
                return await asyncio.gather(*(f() for f in coro_factories))
            t0 = time.perf_counter()
            res = loop.run_until_complete(gather())
            dt = time.perf_counter() - t0
            stats["busy"] += dt
            return res

        while not self.quit.is_set():
            if not self.context.ok():   # Ctrl+C shut ROS down before destroy_node(): stop publishing
                break
            now = time.monotonic()
            with self.lock:
                stop, self.stop_req = self.stop_req, False
                vel, self.vel_new = self.vel_new, None
                last_vel = self.last_vel_time
                target, ver = self.target, self.target_ver
                rx, self.n_target_rx = self.n_target_rx, 0
            stats["rx"] += rx

            reqs = []           # coroutine factories for this cycle
            move_axes = []      # (axis index, value) of move abs in this cycle
            if stop:
                reqs += [lambda: self.x.stop_async(wait_until_idle=False),
                         lambda: self.y.stop_async(wait_until_idle=False)]
                self.sent = [None, None]    # so that the same target is re-sent after a stop
            elif vel is not None:
                reqs += [lambda v=vel[0]: self.x.move_velocity_async(v, MMPS),
                         lambda v=vel[1]: self.y.move_velocity_async(v, MMPS)]
                self.sent = [None, None]    # so that the same target is re-sent after a velocity command
            elif last_vel is not None and now - last_vel > self.cmd_timeout:
                self.get_logger().warn("cmd_vel timeout -> stop")
                with self.lock:
                    if self.last_vel_time == last_vel:   # no newer command arrived meanwhile
                        self.last_vel_time = None
                        self.target = None
                reqs += [lambda: self.x.stop_async(wait_until_idle=False),
                         lambda: self.y.stop_async(wait_until_idle=False)]
                self.sent = [None, None]
            elif target is not None and last_vel is None:
                if ver != self.used_ver:
                    self.used_ver = ver
                    stats["used"] += 1
                for i in (0, 1):
                    if self.sent[i] is None or abs(target[i] - self.sent[i]) > self.cmd_deadband:
                        move_axes.append((i, target[i]))
                for i, v in move_axes:
                    reqs.append(lambda a=axes[i], v=v: a.move_absolute_async(v, MM, wait_until_idle=False))

            do_read = now >= next_read
            if do_read:
                next_read += read_period
                if next_read < now:
                    next_read = now + read_period
                reqs += [lambda: self.x.get_position_async(MM), lambda: self.y.get_position_async(MM)]

            if reqs:
                t_req = self.get_clock().now()
                try:
                    res = run(reqs)
                    t_rep = self.get_clock().now()
                    for i, v in move_axes:
                        self.sent[i] = v
                    stats["moves"] += len(move_axes)
                    if do_read:
                        stats["reads"] += 1
                        out = PointStamped()
                        # time of the read: midpoint between request and reply
                        out.header.stamp = Time(nanoseconds=(t_req.nanoseconds + t_rep.nanoseconds) // 2,
                                                clock_type=t_req.clock_type).to_msg()
                        out.header.frame_id = "stage_base"
                        out.point.x, out.point.y = res[-2], res[-1]
                        self.pub.publish(out)
                except Exception as e:  # warning flags, communication errors, etc.
                    stats["err"] += 1
                    self.get_logger().error(f"serial cycle failed: {e}", throttle_duration_sec=1.0)

            # ---- 1 s statistics ----
            if now - t_stats >= 1.0:
                span = now - t_stats
                self.get_logger().info(
                    f"stats: busy {100.0 * stats['busy'] / span:.0f} %, moves {stats['moves']}, "
                    f"reads {stats['reads']}, targets rx {stats['rx']} used {stats['used']} "
                    f"dropped {max(0, stats['rx'] - stats['used'])}, errors {stats['err']}")
                stats = dict(busy=0.0, moves=0, reads=0, rx=0, used=0, err=0)
                t_stats = now

            next_cycle += period
            delay = next_cycle - time.monotonic()
            if delay > 0:
                self.quit.wait(delay)
            else:
                next_cycle = time.monotonic()   # overrun: no catch-up burst
        loop.close()

    def destroy_node(self):
        try:
            self.quit.set()
            self.worker.join(timeout=2.0)
            try:
                self.x.stop(wait_until_idle=False)
                self.y.stop(wait_until_idle=False)
            finally:
                self.conn.close()
        finally:
            super().destroy_node()


def main():
    rclpy.init()
    node = ZaberStageNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C: either one, depending on timing
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():          # Ctrl+C already shuts the context down in Jazzy
            rclpy.shutdown()


if __name__ == "__main__":
    main()
