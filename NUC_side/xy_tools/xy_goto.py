#!/usr/bin/env python3
"""xy_goto.py - interactive go-to test tool for the Zaber XY stage (direct serial, no ROS).

THIS SCRIPT MOVES THE STAGE (unless --sim).

The ROS stage node (zaber_stage_node.py / zaber_stage_node_v2.py) must NOT run at the same time:
both open the same serial port.

Hardware (bring-up 2026-11-26/27): 2 x Zaber X-LSM050B-E03, travel 0-50.8 mm, centre 25.4 mm,
device 1 = X (+X = robot forward), device 2 = Y (+Y = robot left), home corner = rear-right,
115200 baud, maxspeed 100 mm/s, accel 500 mm/s^2, homing ~24 mm/s. The stage loses its reference
at power-off, so it is homed at start unless --no-home.

Prompt commands
  x y        absolute move in stage coordinates [mm] (clamped to --lim, warning if clamped)
  r dx dy    relative move (relative to the last commanded target, else to the measured position)
  c          go to centre (25.4, 25.4)
  w          wait until both axes are idle, print final position and error (target - measured)
  p          print current position
  s          stop both axes
  h          home both axes
  seq        sequence mode (pen drawing, one Enter per move):
               seq                      enter points one per line ("x y"), empty line ends
               seq 10 10 40 10 40 40    points on one line
               seq file.csv             points from a CSV (x, y columns; header optional)
             asks: speed, close the loop back to P1 (y/N), repeats; shows the list and asks to start.
             Run: "Pen UP. Enter -> go to P1", "Lower pen, then Enter -> draw to P2", then one Enter per
             point. During a sequence: s + Enter = stop and abort, b + Enter = go back to the start of the
             last segment (pen state unchanged; the next Enter redraws it), Ctrl+C = safe save and exit.
             The stage never moves without an Enter. At the end: "Raise pen, Enter -> back to prompt".
  q          quit (same save path as Ctrl+C)
  help       this list

Outputs (in --outdir)
  xygoto_<YYYYmmdd_HHMMSS>[_tag]_samples.csv   fixed-rate log (--rate Hz)
  xygoto_<YYYYmmdd_HHMMSS>[_tag]_targets.csv   one row per target
  xygoto_<YYYYmmdd_HHMMSS>[_tag]_meta.json     run settings and summary

Uses only the standard library + zaber-motion (zaber_motion is imported only without --sim).
Hardware calls are copied from the tested snapshot xy_stage_3688f06 (xy_stage_common.py,
xy_stage_move.py, zaber_stage_node.py). Items not confirmed there are marked "# CHECK on NUC".
"""
import argparse
import concurrent.futures
import contextlib
import csv
import json
import math
import os
import queue
import random
import signal
import sys
import threading
import time

SCRIPT_VERSION = "xy_goto 0.4 (2026-12-03)"
BASE_FILES = ["xy_stage_3688f06/xy_stage/xy_stage_common.py",
              "xy_stage_3688f06/xy_stage/xy_stage_move.py",
              "xy_stage_3688f06/xy_stage/zaber_stage_node.py"]

HERE = os.path.dirname(os.path.abspath(__file__))
DB_DIR = os.path.join(HERE, ".zaber_db")      # device DB store kept in ~/tbh_mc/xy_stage/.zaber_db
DEFAULT_PORT = "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_<SERIAL>-if00-port0"
BAUD = 115200
BY_ID = "/dev/serial/by-id"
FORBIDDEN_TAGS = ("Xsens", "Arduino")         # robot devices that must never be opened

CENTRE_MM = 25.4
TRAVEL_MAX_MM = 50.8                          # X-LSM050B; the real value is read from limit.max
MAXSPEED_MMPS = 100.0                         # device maxspeed (bring-up); --speed may not exceed it
SKIP_MM = 0.02                                # skip a move per axis if the target changed less than this
ARRIVE_TOL_MM = 0.02                          # arrival: both idle, or both within this ...
ARRIVE_HOLD_S = 0.2                           # ... for this long
HOME_TIMEOUT_S = 120.0
FLUSH_EVERY_S = 0.5

HELP_TEXT = __doc__.split("Prompt commands")[1].split("Outputs")[0]

SAMPLE_COLS = ["t_wall", "t", "target_id", "x_cmd", "y_cmd", "x_pos", "y_pos",
               "x_busy", "y_busy", "dt_read_ms", "seq_id", "seg_id", "pen_state",
               "t_req", "t_x", "t_y", "skew_ms", "x_flag", "y_flag", "cycle_ms"]
OVERRUN_FRAC = 0.7                            # a cycle longer than this share of the period is an overrun
OVERRUN_WARN_S = 5.0                          # at most one overrun warning per this time
TARGET_COLS = ["target_id", "t_cmd", "x_cmd", "y_cmd", "clamped", "t_arrive", "x_final", "y_final",
               "err_x", "err_y", "move_time_s", "status", "dt_send_ms", "n_axes_sent",
               "seq_id", "seg_id", "t_enter", "cmd_delay_ms"]


class SeqAbort(Exception):
    """Sequence aborted by the user ('s')."""


def read_ftdi_latency(port):
    """FTDI latency_timer [ms] of the USB-serial adapter behind port, or None (Linux /sys only).

    With the default 16 ms each Zaber request/reply takes ~16-20 ms instead of ~6 ms at 1 ms.
    """
    try:
        dev = os.path.basename(os.path.realpath(port))
        with open(f"/sys/bus/usb-serial/devices/{dev}/latency_timer") as f:
            return int(f.read().strip())
    except (OSError, ValueError):
        return None


# =============================================================================================
# Hardware access: everything that talks to the stage is in ZaberXY (or the drop-in FakeZaberXY)
# =============================================================================================
class PriorityLock:
    """Serial-access lock where commands (move, stop, home) go before the logger.

    The logger takes it with low() once per sample and releases it between samples. A command
    (high()) registers first; low() then waits until no command is waiting, so a stop is sent as soon
    as the current sample's requests have returned (at most one request time, X and Y run in parallel).
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._cv = threading.Condition()
        self._waiting = 0

    @contextlib.contextmanager
    def high(self):
        with self._cv:
            self._waiting += 1
        self._lock.acquire()
        with self._cv:
            self._waiting -= 1
            self._cv.notify_all()
        try:
            yield
        finally:
            self._lock.release()

    @contextlib.contextmanager
    def low(self):
        with self._cv:
            while self._waiting > 0:
                self._cv.wait(0.05)
        self._lock.acquire()
        try:
            yield
        finally:
            self._lock.release()


class StageBase:
    """Common part: per-axis requests for X and Y are issued in parallel (two worker threads), as node v2 does.

    Subclasses implement _read_axis(k) -> (pos_mm, busy, warning_flag), _move_axis(k, v, speed, accel),
    _stop_axis(k), _home_axis(k), _is_homed_axis(k).
    """

    def _init_common(self):
        self.io = PriorityLock()
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=2, thread_name_prefix="axis")
        self.limit_max = {"x": TRAVEL_MAX_MM, "y": TRAVEL_MAX_MM}

    def _both(self, fn, keys=("x", "y")):
        """Run fn(k) for each axis in parallel; return {k: (result, t_reply_perf_counter)}."""
        def call(k):
            r = fn(k)
            return r, time.perf_counter()
        futs = {k: self.pool.submit(call, k) for k in keys}
        return {k: f.result() for k, f in futs.items()}

    def read(self):
        """One request per axis, X and Y in parallel. Returns dict x, y, xb, yb, xf, yf, t_req, t_x, t_y
        (times = time.perf_counter())."""
        with self.io.low():
            t_req = time.perf_counter()
            r = self._both(self._read_axis)
        (x, xb, xf), t_x = r["x"]
        (y, yb, yf), t_y = r["y"]
        return {"x": x, "y": y, "xb": xb, "yb": yb, "xf": xf, "yf": yf, "t_req": t_req, "t_x": t_x, "t_y": t_y}

    def move_abs(self, targets, speed, accel=None):
        """Non-blocking absolute move (a new move abs during motion changes the target on the fly).
        targets = {"x": mm, "y": mm} (subset allowed); the axes are commanded in parallel."""
        if not targets:
            return
        with self.io.high():
            self._both(lambda k: self._move_axis(k, targets[k], speed, accel), keys=tuple(targets))

    def stop(self):
        with self.io.high():
            self._both(self._stop_axis)

    def home(self):
        with self.io.high():
            self._both(self._home_axis)

    def is_homed(self):
        with self.io.high():
            r = self._both(self._is_homed_axis)
        return all(v for v, _ in r.values())

    def shutdown_pool(self):
        self.pool.shutdown(wait=False)


def port_users(real):
    """PIDs (other than this one) that have the tty open, from /proc/*/fd (Linux). [] elsewhere."""
    users = []
    if not os.path.isdir("/proc"):
        return users
    me = os.getpid()
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid) == me:
            continue
        fd_dir = f"/proc/{pid}/fd"
        try:
            for fd in os.listdir(fd_dir):
                try:
                    if os.readlink(os.path.join(fd_dir, fd)) == real:
                        try:
                            with open(f"/proc/{pid}/cmdline", "rb") as f:
                                cmd = f.read().replace(b"\0", b" ").decode(errors="replace").strip()
                        except OSError:
                            cmd = "?"
                        users.append((int(pid), cmd))
                        break
                except OSError:
                    continue
        except OSError:          # no permission (other users' processes) or process gone
            continue
    return users


class ZaberXY(StageBase):
    """Two single-axis Zaber devices (X, Y) on one serial chain."""

    def __init__(self, port, x_device=1, y_device=2):
        self.port = port
        self.x_device, self.y_device = x_device, y_device
        self.conn = None
        self.axes = {}
        self.addr = {}
        self.mm_per_native = {}
        self._init_common()

    @staticmethod
    def check_port(port):
        """Raise if the port does not exist, resolves to a forbidden robot device (from xy_stage_common),
        or is already open in another process (on Linux a second open does not fail: replies would mix)."""
        real = os.path.realpath(port)
        if not os.path.exists(real):
            raise SystemExit(f"port {port} does not exist")
        if os.path.isdir(BY_ID):
            for name in os.listdir(BY_ID):
                if os.path.realpath(os.path.join(BY_ID, name)) == real and any(t in name for t in FORBIDDEN_TAGS):
                    raise SystemExit(f"refusing to open {port} -> {real}: it is {name}")
        users = port_users(real)
        if users:
            raise SystemExit(f"{real} is already open by: " + "; ".join(f"PID {p} ({c})" for p, c in users)
                             + ". Stop that process (e.g. the ROS stage node) first.")
        # processes of other users are not visible without root: CHECK on NUC (fuser -v <tty> as a cross-check)
        return real

    def connect(self):
        # Imported here so that --sim runs without zaber-motion installed.
        from zaber_motion import Library, Units
        from zaber_motion.ascii import Connection
        self.MM = Units.LENGTH_MILLIMETRES
        self.MMPS = Units.VELOCITY_MILLIMETRES_PER_SECOND
        self.MMPS2 = Units.ACCELERATION_MILLIMETRES_PER_SECOND_SQUARED
        self.check_port(self.port)
        os.makedirs(DB_DIR, exist_ok=True)
        Library.enable_device_db_store(DB_DIR)
        # exclusive=True: CHECK on NUC: exact exception type/message when the port is busy.
        self.conn = Connection.open_serial_port(self.port, baud_rate=BAUD, exclusive=True)
        self.conn.enable_alerts()
        self.conn.detect_devices()
        self.axes = {"x": self.conn.get_device(self.x_device).get_axis(1),
                     "y": self.conn.get_device(self.y_device).get_axis(1)}
        self.addr = {k: ax.device.device_address for k, ax in self.axes.items()}
        for k, ax in self.axes.items():
            self.limit_max[k] = ax.settings.get("limit.max", self.MM)
            # position conversion factor read once (linear for this linear stage); CHECK on NUC that
            # factor * native equals settings.convert_from_native_units("pos", native, MM) (printed here)
            n_ref = 1.0e6
            self.mm_per_native[k] = ax.settings.convert_from_native_units("pos", n_ref, self.MM) / n_ref
            print(f"axis {k}: device {self.addr[k]}, limit.max {self.limit_max[k]:.3f} mm, "
                  f"{self.mm_per_native[k] * 1e6:.4f} um per native step", flush=True)

    def _read_axis(self, k):
        # One addressed 'get pos' returns position (.data, native units), busy (.status) and the warning
        # flag (.warning_flag, '--' = none, 'WR' = no reference/not homed, 'FF'/'FS' = faults).
        # generic_command(device=, axis=) and .status are as in the snapshot (xy_stage_move.py);
        # .warning_flag is not used there: CHECK on NUC. Possibly concurrent calls on one Connection
        # (two threads) are supported by zaber-motion (message routing by device): CHECK on NUC.
        rep = self.conn.generic_command("get pos", device=self.addr[k], axis=1)
        return (float(rep.data) * self.mm_per_native[k], rep.status == "BUSY",
                getattr(rep, "warning_flag", "") or "")

    def _move_axis(self, k, v, speed, accel):
        kw = {"velocity": speed, "velocity_unit": self.MMPS}
        if accel is not None:
            kw.update(acceleration=accel, acceleration_unit=self.MMPS2)
        self.axes[k].move_absolute(v, self.MM, wait_until_idle=False, **kw)

    def _stop_axis(self, k):
        # CHECK on NUC: stop during homing leaves the axis un-homed?
        self.axes[k].stop(wait_until_idle=False)

    def _home_axis(self, k):
        self.axes[k].home(wait_until_idle=False)

    def _is_homed_axis(self, k):
        return self.axes[k].is_homed()

    def close(self):
        if self.conn is not None:
            with self.io.high():
                self.conn.close()
            self.conn = None
        self.shutdown_pool()


class FakeZaberXY(StageBase):
    """Simulated stage with the same interface as ZaberXY (for --sim; no hardware, standard library only).

    Per axis a reference moves toward the target at the move speed (homing at 24 mm/s); the position
    follows the reference with a first-order lag (tau); the reported position has 0.005 mm noise.
    Each request takes req_ms (+-10 %, e.g. 6 ms at FTDI latency 1 ms, 16 ms at 16 ms); X and Y requests
    overlap (parallel). The position is sampled at the middle of the request. Warning flag 'WR' until homed.
    """
    TAU_S = 0.05
    NOISE_MM = 0.005
    HOME_SPEED = 24.0

    def __init__(self, port="SIM", x_device=1, y_device=2, seed=1, req_ms=6.0):
        self.port = port
        self.req_s = req_ms / 1e3
        self.slock = threading.Lock()          # protects the simulated state only
        self.rng = random.Random(seed)
        # unknown position at power-on, not homed
        self.st = {k: {"ref": p, "pos": p, "tgt": p, "v": 0.0, "homed": False, "homing": False}
                   for k, p in (("x", 18.3), ("y", 31.7))}
        self.t_last = time.perf_counter()
        self._init_common()

    def connect(self):
        time.sleep(0.05)

    def _req(self):
        return self.req_s * (1.0 + 0.1 * (2.0 * self.rng.random() - 1.0))

    def _update(self):
        now = time.perf_counter()
        dt = now - self.t_last
        self.t_last = now
        a = 1.0 - math.exp(-dt / self.TAU_S) if dt > 0 else 0.0
        for s in self.st.values():
            d = s["tgt"] - s["ref"]
            step = s["v"] * dt
            s["ref"] = s["tgt"] if abs(d) <= step else s["ref"] + math.copysign(step, d)
            s["pos"] += a * (s["ref"] - s["pos"])
            if s["homing"] and not self._busy(s):
                s["homing"], s["homed"], s["pos"], s["ref"] = False, True, 0.0, 0.0

    @staticmethod
    def _busy(s):
        return s["ref"] != s["tgt"] or abs(s["pos"] - s["tgt"]) > 0.0005

    def _read_axis(self, k):
        d = self._req()
        time.sleep(d / 2)
        with self.slock:
            self._update()
            s = self.st[k]
            r = (s["pos"] + self.rng.gauss(0, self.NOISE_MM), self._busy(s), "--" if s["homed"] else "WR")
        time.sleep(d / 2)
        return r

    def _move_axis(self, k, v, speed, accel):
        d = self._req()
        time.sleep(d / 2)
        with self.slock:
            self._update()
            s = self.st[k]
            s["tgt"], s["v"], s["homing"] = v, speed, False
        time.sleep(d / 2)

    def _stop_axis(self, k):
        d = self._req()
        time.sleep(d / 2)
        with self.slock:
            self._update()
            s = self.st[k]
            # simple model: stop at the current reference (the real stage decelerates)
            s["tgt"], s["homing"] = s["ref"], False
        time.sleep(d / 2)

    def _home_axis(self, k):
        time.sleep(self._req())
        with self.slock:
            self._update()
            s = self.st[k]
            s["tgt"], s["v"], s["homing"] = 0.0, self.HOME_SPEED, True

    def _is_homed_axis(self, k):
        time.sleep(self._req())
        with self.slock:
            return self.st[k]["homed"]

    def close(self):
        self.shutdown_pool()


# =============================================================================================
# Application
# =============================================================================================
def fmt(v, nd=4):
    return "" if v is None else f"{v:.{nd}f}"


class XYGoto:
    def __init__(self, args, stage):
        self.a = args
        self.stage = stage
        self.state_lock = threading.Lock()     # protects cmd / pending / latest / done (not serial I/O)
        self.files_lock = threading.Lock()
        self.stop_evt = threading.Event()
        self.stopping = False                  # set once by the first Ctrl+C / q
        self.t0_mono = time.perf_counter()
        self.t0_wall = time.time()
        self.cmd = None                        # active command: dict(id, x, y) or None
        self.sent = {"x": None, "y": None}     # last value sent per axis (for the 0.02 mm skip)
        self.pending = None                    # target record waiting for arrival
        self.done = []                         # finalised target records to be written
        self.latest = None                     # latest sample dict
        self.next_id = 1
        self.n_targets = 0
        self.n_samples = 0
        self.n_read_err = 0
        self.t_first = self.t_last = None      # time of the first/last logged sample
        self.homed = False
        self.logger = None
        self.f_s = self.f_t = None
        self.lines = queue.Queue()             # stdin lines (filled by the reader thread)
        self.final = {}                        # target id -> finalised record
        self.seq_ctx = {"seq_id": 0, "seg_id": "", "pen": ""}   # logged with every sample
        self.sequences = []                    # sequence plans + pen events (meta file)
        self.n_seq = 0
        self.n_cycles = 0
        self.n_overruns = 0                    # cycles > OVERRUN_FRAC * period
        self.n_late = 0                        # cycles > period (schedule re-anchored)
        self.cycle_max_ms = 0.0
        self.t_last_overrun_warn = -1e9
        self.flags = {"x": "", "y": ""}         # latest warning flags

    # ---------- time ----------
    # time.perf_counter: monotonic and high-resolution everywhere (time.monotonic ticks at ~15.6 ms on Windows)
    def now(self):
        return time.perf_counter() - self.t0_mono

    # ---------- files ----------
    def open_files(self):
        os.makedirs(self.a.outdir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(self.t0_wall))
        tag = ("_" + "".join(c if (c.isalnum() or c in "-_") else "_" for c in self.a.tag)) if self.a.tag else ""
        base = os.path.join(self.a.outdir, f"xygoto_{stamp}{tag}")
        self.p_samples, self.p_targets, self.p_meta = base + "_samples.csv", base + "_targets.csv", base + "_meta.json"
        self.f_s = open(self.p_samples, "w", newline="")
        self.f_t = open(self.p_targets, "w", newline="")
        self.w_s, self.w_t = csv.writer(self.f_s), csv.writer(self.f_t)
        self.w_s.writerow(SAMPLE_COLS)
        self.w_t.writerow(TARGET_COLS)
        self.f_s.flush()
        self.f_t.flush()

    def write_done_targets(self):
        """Write finalised target rows (called by the logger thread, and at shutdown after it ended)."""
        with self.state_lock:
            rows, self.done = self.done, []
        if not rows:
            return
        with self.files_lock:
            if self.f_t is None:
                return
            for r in rows:
                self.w_t.writerow([r["id"], fmt(r["t_cmd"], 3), fmt(r["x"]), fmt(r["y"]), int(r["clamped"]),
                                   fmt(r.get("t_arrive"), 3), fmt(r.get("x_final")), fmt(r.get("y_final")),
                                   fmt(r.get("err_x")), fmt(r.get("err_y")), fmt(r.get("move_time"), 3),
                                   r["status"], fmt(r.get("dt_send_ms"), 2), r.get("n_sent", ""),
                                   r.get("seq_id", 0), r.get("seg_id", ""), fmt(r.get("t_enter"), 3),
                                   fmt(r.get("cmd_delay_ms"), 2)])

    # ---------- target bookkeeping (caller holds state_lock) ----------
    def _finalise(self, status, sample, t_arrive=None):
        r = self.pending
        if r is None:
            return
        self.pending = None
        r["status"] = status
        if sample is not None:
            r["x_final"], r["y_final"] = sample["x"], sample["y"]
            r["err_x"], r["err_y"] = r["x"] - sample["x"], r["y"] - sample["y"]
            t_end = t_arrive if t_arrive is not None else sample["t"]
            r["move_time"] = t_end - r["t_cmd"]
        r["t_arrive"] = t_arrive
        self.done.append(r)
        self.final[r["id"]] = r
        return r

    def _check_arrival(self, s):
        """Called by the logger for each sample (holding state_lock). Returns the record if it just arrived."""
        r = self.pending
        if r is None or s["t_start"] <= r["t_gate"]:
            return None
        if not s["xb"] and not s["yb"]:
            return self._finalise("reached", s, t_arrive=s["t"])
        inside = abs(r["x"] - s["x"]) <= ARRIVE_TOL_MM and abs(r["y"] - s["y"]) <= ARRIVE_TOL_MM
        if not inside:
            r["t_in"] = None
        elif r.get("t_in") is None:
            r["t_in"] = s["t"]
        elif s["t"] - r["t_in"] >= ARRIVE_HOLD_S:
            return self._finalise("reached_tol", s, t_arrive=r["t_in"])
        return None

    # ---------- logger thread ----------
    def logger_loop(self):
        """One parallel X/Y request pair per period. The serial lock is held only for the requests
        (released between samples), and commands waiting for it go first (PriorityLock)."""
        period = 1.0 / self.a.rate
        t_next = time.perf_counter()
        last_flush = time.perf_counter()
        while not self.stop_evt.is_set():
            t_cycle = time.perf_counter()
            t_wall = time.time()
            try:
                r = self.stage.read()
            except Exception as e:  # communication errors, ...
                self.n_read_err += 1
                if self.n_read_err <= 5 or self.n_read_err % 100 == 0:
                    print(f"\n[logger] position read failed ({self.n_read_err}): {e}", flush=True)
                r = None
            if r is not None:
                t_req, t_x, t_y = (r[k] - self.t0_mono for k in ("t_req", "t_x", "t_y"))
                dt_ms = (max(t_x, t_y) - t_req) * 1e3
                s = {"t": 0.5 * (t_x + t_y), "t_start": t_req, "x": r["x"], "y": r["y"], "xb": r["xb"],
                     "yb": r["yb"]}
                for k, f in (("x", r["xf"]), ("y", r["yf"])):
                    if f not in ("", "--") and f != self.flags[k]:
                        print(f"\n[logger] axis {k} warning flag {f}", flush=True)
                    self.flags[k] = f
                with self.state_lock:
                    c = self.cmd
                    ctx = dict(self.seq_ctx)
                    self.latest = s
                    arrived = self._check_arrival(s)
                cyc_ms = (time.perf_counter() - t_cycle) * 1e3
                with self.files_lock:
                    if self.f_s is not None:
                        self.w_s.writerow([f"{t_wall:.6f}", f"{s['t']:.4f}", c["id"] if c else 0,
                                           fmt(c["x"]) if c else "", fmt(c["y"]) if c else "",
                                           f"{r['x']:.4f}", f"{r['y']:.4f}", int(r["xb"]), int(r["yb"]),
                                           f"{dt_ms:.2f}", ctx["seq_id"], ctx["seg_id"], ctx["pen"],
                                           f"{t_req:.4f}", f"{t_x:.4f}", f"{t_y:.4f}",
                                           f"{(t_x - t_y) * 1e3:.2f}", r["xf"], r["yf"], f"{cyc_ms:.2f}"])
                        self.n_samples += 1
                        if self.t_first is None:
                            self.t_first = s["t"]
                        self.t_last = s["t"]
                if arrived is not None:
                    rr = arrived
                    print(f"\nT{rr['id']} reached ({rr['x']:.3f}, {rr['y']:.3f}) final ({rr['x_final']:.3f}, "
                          f"{rr['y_final']:.3f}) err ({rr['err_x']:+.3f}, {rr['err_y']:+.3f}) mm in "
                          f"{rr['move_time']:.2f} s" + ("" if rr["status"] == "reached" else " (within tol)"),
                          flush=True)
            self.write_done_targets()
            if time.perf_counter() - last_flush >= FLUSH_EVERY_S:
                with self.files_lock:
                    if self.f_s is not None:
                        self.f_s.flush()
                        self.f_t.flush()
                last_flush = time.perf_counter()
            # cycle accounting (requests + bookkeeping + file writes)
            work = time.perf_counter() - t_cycle
            self.n_cycles += 1
            self.cycle_max_ms = max(self.cycle_max_ms, work * 1e3)
            if work > OVERRUN_FRAC * period:
                self.n_overruns += 1
                if time.perf_counter() - self.t_last_overrun_warn >= OVERRUN_WARN_S:
                    self.t_last_overrun_warn = time.perf_counter()
                    print(f"\n[logger] WARNING: cycle {work * 1e3:.1f} ms > {OVERRUN_FRAC:.0%} of the "
                          f"{period * 1e3:.0f} ms period ({self.n_overruns} overruns so far). Check the FTDI "
                          f"latency_timer or lower --rate.", flush=True)
            t_next += period
            delay = t_next - time.perf_counter()
            if delay < -period:          # late by more than one period: do not burst, re-anchor
                self.n_late += 1
                t_next = time.perf_counter()
                delay = 0.0
            # time.sleep is high-resolution (Linux; Windows since Python 3.11). Event.wait(timeout) is not on
            # Windows (~15.6 ms ticks), so sleep in short chunks and check the stop flag in between.
            while delay > 0 and not self.stop_evt.is_set():
                time.sleep(min(delay, 0.05))
                delay = t_next - time.perf_counter()

    # ---------- waiting helpers (main thread, interruptible by Ctrl+C) ----------
    def wait_idle(self, t_after, timeout):
        """Wait until a sample taken after t_after shows both axes idle. Returns the sample or None."""
        t_end = self.now() + timeout
        while self.now() < t_end:
            with self.state_lock:
                s = self.latest
            if s is not None and s["t_start"] > t_after and not s["xb"] and not s["yb"]:
                return s
            time.sleep(0.02)
        return None

    def latest_after(self, t_after, timeout=1.0):
        t_end = self.now() + timeout
        while self.now() < t_end:
            with self.state_lock:
                s = self.latest
            if s is not None and s["t_start"] > t_after:
                return s
            time.sleep(0.01)
        return None

    # ---------- commands ----------
    def do_home(self):
        with self.state_lock:
            self._finalise("home", self.latest)
            self.cmd = None
            self.sent = {"x": None, "y": None}
        print("homing X/Y (device homing speed ~24 mm/s) ...", flush=True)
        t_cmd = self.now()
        self.stage.home()
        t = self.now()     # samples started after this see the homing motion
        s = self.wait_idle(t, HOME_TIMEOUT_S)
        self.homed = self.stage.is_homed()
        if s is None:
            print(f"WARNING: homing not finished after {HOME_TIMEOUT_S:.0f} s; stopping", flush=True)
            self.stage.stop()
        print(f"homing done in {self.now() - t_cmd:.2f} s, homed={self.homed}", flush=True)
        self.print_pos()

    def print_pos(self):
        s = self.latest_after(self.now())
        if s is None:
            print("no position sample", flush=True)
            return
        print(f"pos ({s['x']:.4f}, {s['y']:.4f}) mm  busy x={int(s['xb'])} y={int(s['yb'])}", flush=True)

    def do_move(self, x, y, speed=None, seq_id=0, seg_id="", t_enter=None):
        """Send a go-to. Returns the target id, or None if refused."""
        speed = speed or self.a.speed
        if not (math.isfinite(x) and math.isfinite(y)):
            print("non-finite target ignored", flush=True)
            return None
        if not self.homed:
            print("stage not homed: use 'h' first (moves refused)", flush=True)
            return None
        lo, hi = self.lim
        cx, cy = min(max(x, lo), hi), min(max(y, lo), hi)
        clamped = (cx, cy) != (x, y)
        if clamped:
            print(f"WARNING: target ({x:.3f}, {y:.3f}) clamped to ({cx:.3f}, {cy:.3f}) mm (--lim {lo:g} {hi:g})",
                  flush=True)
        with self.state_lock:
            prev = self.pending
            self._finalise("replaced", self.latest)
            tid = self.next_id
            self.next_id += 1
            # newest-target-only: skip an axis whose target changed by less than SKIP_MM
            send = {k: v for k, v in (("x", cx), ("y", cy))
                    if self.sent[k] is None or abs(v - self.sent[k]) >= SKIP_MM}
        if prev is not None:
            print(f"(T{prev['id']} replaced before arrival)", flush=True)
        t_cmd = self.now()
        if send:
            self.stage.move_abs(send, speed, self.a.accel)
        t_sent = self.now()
        with self.state_lock:
            self.sent.update(send)
            self.cmd = {"id": tid, "x": cx, "y": cy}
            self.pending = {"id": tid, "t_cmd": t_cmd, "t_gate": t_sent, "x": cx, "y": cy, "clamped": clamped,
                            "t_in": None, "dt_send_ms": (t_sent - t_cmd) * 1e3, "n_sent": len(send),
                            "seq_id": seq_id, "seg_id": seg_id, "t_enter": t_enter,
                            "cmd_delay_ms": None if t_enter is None else (t_cmd - t_enter) * 1e3}
            self.n_targets += 1
        skipped = [k for k in ("x", "y") if k not in send]
        print(f"T{tid} -> ({cx:.3f}, {cy:.3f}) mm at {speed:g} mm/s"
              + (f"  (skipped {','.join(skipped)}: change < {SKIP_MM} mm)" if skipped else ""), flush=True)
        return tid

    def do_wait(self):
        with self.state_lock:
            c = self.cmd
            s0 = self.latest
        if c is not None and s0 is not None:
            dist = max(abs(c["x"] - s0["x"]), abs(c["y"] - s0["y"]))
            timeout = 3.0 * dist / self.a.speed + 10.0
        else:
            timeout = 30.0
        s = self.wait_idle(self.now(), timeout)
        if s is None:
            print(f"WARNING: axes still busy after {timeout:.1f} s", flush=True)
            return
        if c is None:
            print(f"idle at ({s['x']:.4f}, {s['y']:.4f}) mm (no active target)", flush=True)
        else:
            print(f"T{c['id']} idle: target ({c['x']:.3f}, {c['y']:.3f}) final ({s['x']:.4f}, {s['y']:.4f}) "
                  f"err ({c['x'] - s['x']:+.4f}, {c['y'] - s['y']:+.4f}) mm", flush=True)

    def do_stop(self):
        self.stage.stop()
        with self.state_lock:
            r = self._finalise("stopped", self.latest)
            self.cmd = None
            self.sent = {"x": None, "y": None}
        print("stop sent to both axes" + (f" (T{r['id']} not reached)" if r else ""), flush=True)

    def relative(self, dx, dy):
        with self.state_lock:
            c, s = self.cmd, self.latest
        if c is not None:
            bx, by = c["x"], c["y"]
        elif s is not None:
            bx, by = s["x"], s["y"]
        else:
            print("no position yet", flush=True)
            return
        self.do_move(bx + dx, by + dy)

    # ---------- sequence mode ----------
    def ask(self, prompt):
        """Print a prompt and wait for one line typed AFTER it (earlier input is discarded). EOF -> EOFError."""
        while not self.lines.empty():
            self.lines.get_nowait()
        print(prompt, end="", flush=True)
        while True:
            try:
                ln = self.lines.get(timeout=0.1)
                break
            except queue.Empty:
                continue
        if ln is None:
            raise EOFError
        return ln.strip()

    def seq_points(self, args):
        """Parse the point list: args from the 'seq' line, a CSV file, or lines typed one per point."""
        vals = []
        if len(args) == 1 and args[0].lower().endswith(".csv"):
            with open(args[0], newline="") as f:
                for row in csv.reader(f):
                    try:
                        vals.append((float(row[0]), float(row[1])))
                    except (ValueError, IndexError):
                        continue            # header or empty line
        elif args:
            nums = [float(v) for v in args]
            if len(nums) % 2:
                raise ValueError("odd number of coordinates")
            vals = list(zip(nums[0::2], nums[1::2]))
        else:
            print("enter points one per line as 'x y' [mm]; empty line ends", flush=True)
            while True:
                ln = self.ask(f"  P{len(vals) + 1}: ").replace(",", " ").split()
                if not ln:
                    break
                if len(ln) != 2:
                    print("  need 'x y'", flush=True)
                    continue
                try:
                    vals.append((float(ln[0]), float(ln[1])))
                except ValueError:
                    print("  cannot parse", flush=True)
        return vals

    def seq_wait(self, tid, timeout):
        """Wait until target tid is finalised. 's' + Enter stops and aborts; other input is ignored."""
        t_end = self.now() + timeout
        while self.now() < t_end:
            with self.state_lock:
                r = self.final.get(tid)
            if r is not None:
                return r
            try:
                ln = self.lines.get(timeout=0.02)
            except queue.Empty:
                continue
            if ln is None:
                raise EOFError
            if ln.strip().lower() == "s":
                self.do_stop()
                raise SeqAbort
            print("  (input ignored while moving; s + Enter = stop)", flush=True)
        print(f"WARNING: T{tid} not reached after {timeout:.1f} s", flush=True)
        return None

    def seq_move(self, p, label, speed, seg_id, t_enter):
        with self.state_lock:
            self.seq_ctx["seg_id"] = seg_id
            s0 = self.latest
        tid = self.do_move(p[0], p[1], speed=speed, seq_id=self.n_seq, seg_id=seg_id, t_enter=t_enter)
        if tid is None:
            raise SeqAbort
        dist = math.hypot(p[0] - s0["x"], p[1] - s0["y"]) if s0 else 50.0
        r = self.seq_wait(tid, 3.0 * dist / speed + 10.0)
        if r is not None and r.get("x_final") is not None:
            print(f"{label} reached: final ({r['x_final']:.3f}, {r['y_final']:.3f}) err ({r['err_x']:+.4f}, "
                  f"{r['err_y']:+.4f}) mm in {r['move_time']:.2f} s (Enter->cmd {r['cmd_delay_ms']:.1f} ms)",
                  flush=True)
        return r

    def set_pen(self, state, plan, t):
        with self.state_lock:
            self.seq_ctx["pen"] = state
        plan["pen_events"].append({"pen": state, "t": round(t, 4)})

    def do_seq(self, args):
        if not self.homed:
            print("stage not homed: use 'h' first", flush=True)
            return
        try:
            raw = self.seq_points(args)
        except (OSError, ValueError) as e:
            print(f"seq: {e}", flush=True)
            return
        if len(raw) < 2:
            print("seq: need at least 2 points", flush=True)
            return
        lo, hi = self.lim
        pts, clamped = [], []
        for x, y in raw:
            if not (math.isfinite(x) and math.isfinite(y)):
                print("seq: non-finite point", flush=True)
                return
            cx, cy = min(max(x, lo), hi), min(max(y, lo), hi)
            pts.append((cx, cy))
            clamped.append((cx, cy) != (x, y))
        try:
            sp = self.ask(f"speed [mm/s] (Enter = {self.a.speed:g}): ")
            speed = float(sp) if sp else self.a.speed
            if not (0 < speed <= MAXSPEED_MMPS):
                raise ValueError(f"speed must be in (0, {MAXSPEED_MMPS:g}]")
            close = self.ask("close the loop back to P1? (y/N): ").lower() == "y"
            rp = self.ask("number of repeats (Enter = 1): ")
            repeats = int(rp) if rp else 1
            if repeats < 1:
                raise ValueError("repeats must be >= 1")
        except ValueError as e:
            print(f"seq: {e}", flush=True)
            return
        path = pts + ([pts[0]] if close else [])
        names = [f"P{i + 1}" for i in range(len(pts))] + (["P1"] if close else [])
        print(f"sequence: {len(pts)} points, speed {speed:g} mm/s, close={'yes' if close else 'no'}, "
              f"repeats={repeats}", flush=True)
        for i, (p, c) in enumerate(zip(pts, clamped)):
            print(f"  P{i + 1}: ({p[0]:.3f}, {p[1]:.3f}) mm" + ("  CLAMPED to --lim" if c else ""), flush=True)
        if self.ask("start? (y/N): ").lower() != "y":
            print("sequence cancelled", flush=True)
            return
        self.n_seq += 1
        plan = {"seq_id": self.n_seq, "points": [list(p) for p in pts], "clamped": clamped, "speed_mmps": speed,
                "close": close, "repeats": repeats, "t_start": round(self.now(), 4), "segments": [],
                "pen_events": [], "end": ""}
        self.sequences.append(plan)
        with self.state_lock:
            self.seq_ctx = {"seq_id": self.n_seq, "seg_id": "", "pen": "up"}
        seg = 0
        try:
            for rep in range(repeats):
                if rep == 0 or not close:
                    if rep > 0:
                        self.ask("Raise pen, Enter -> next repeat: ")
                        self.set_pen("up", plan, self.now())
                    a = self.ask("Pen UP. Enter -> go to P1 (s = abort): ")
                    if a.lower() == "s":
                        raise SeqAbort
                    t_e = self.now()
                    plan["segments"].append({"seg_id": 0, "to": "P1", "rep": rep + 1})
                    self.seq_move(path[0], "P1", speed, 0, t_e)
                    first_prompt = f"Lower pen, then Enter -> draw to {names[1]} (s = abort): "
                else:
                    first_prompt = f"Enter -> draw to {names[1]} (repeat {rep + 1}; s = abort, b = redo last): "
                k = 1
                while k < len(path):
                    if k == 1:
                        a = self.ask(first_prompt)
                    else:
                        a = self.ask(f"Enter -> draw to {names[k]} (s = abort, b = redo last segment): ")
                    a = a.lower()
                    t_e = self.now()
                    if a == "s":
                        raise SeqAbort
                    if a == "b":
                        if k == 1:
                            print("  nothing to redo yet", flush=True)
                            continue
                        print(f"  back to {names[k - 2]} (pen state unchanged: raise the pen first if needed); "
                              f"the next Enter redraws {names[k - 2]}->{names[k - 1]}", flush=True)
                        plan["segments"].append({"seg_id": -seg, "to": names[k - 2], "rep": rep + 1, "back": True})
                        self.seq_move(path[k - 2], names[k - 2], speed, -seg, t_e)
                        k -= 1
                        seg -= 1
                        continue
                    if k == 1 and (rep == 0 or not close):
                        self.set_pen("down", plan, t_e)
                    seg += 1
                    plan["segments"].append({"seg_id": seg, "from": names[k - 1], "to": names[k], "rep": rep + 1})
                    self.seq_move(path[k], names[k], speed, seg, t_e)
                    k += 1
            self.ask("Raise pen, Enter -> back to prompt: ")
            self.set_pen("up", plan, self.now())
            plan["end"] = "done"
            print(f"sequence {self.n_seq} done", flush=True)
        except SeqAbort:
            plan["end"] = "aborted"
            print(f"sequence {self.n_seq} aborted (stage stopped if it was moving). Raise the pen.", flush=True)
        finally:
            if not plan["end"]:
                plan["end"] = "interrupted"
            plan["t_end"] = round(self.now(), 4)
            with self.state_lock:
                self.seq_ctx = {"seq_id": 0, "seg_id": "", "pen": ""}

    def handle(self, line):
        """Execute one prompt line. Returns False to quit."""
        parts = line.replace(",", " ").split()
        if not parts:
            return True
        cmd = parts[0].lower()
        try:
            if cmd == "q":
                return False
            elif cmd == "help":
                print("commands:" + HELP_TEXT, flush=True)
            elif cmd == "c" and len(parts) == 1:
                self.do_move(CENTRE_MM, CENTRE_MM)
            elif cmd == "w" and len(parts) == 1:
                self.do_wait()
            elif cmd == "p" and len(parts) == 1:
                self.print_pos()
            elif cmd == "s" and len(parts) == 1:
                self.do_stop()
            elif cmd == "h" and len(parts) == 1:
                self.do_home()
            elif cmd == "seq":
                self.do_seq(parts[1:])
            elif cmd == "r" and len(parts) == 3:
                self.relative(float(parts[1]), float(parts[2]))
            elif len(parts) == 2:
                self.do_move(float(parts[0]), float(parts[1]))
            else:
                print(f"unknown command: {line.strip()!r} (type help)", flush=True)
        except ValueError:
            print(f"cannot parse numbers in {line.strip()!r}", flush=True)
        return True

    # ---------- signals ----------
    def on_signal(self, signum, frame):
        if self.stopping:
            print("\n(shutdown already in progress; signal ignored)", flush=True)
            return
        self.stopping = True
        raise KeyboardInterrupt

    def install_signals(self):
        signal.signal(signal.SIGINT, self.on_signal)
        signal.signal(signal.SIGTERM, self.on_signal)
        if hasattr(signal, "SIGBREAK"):          # Windows CTRL_BREAK (used by the PC sim test)
            signal.signal(signal.SIGBREAK, self.on_signal)

    # ---------- main ----------
    def run(self):
        a = self.a
        self.install_signals()
        reason = "error"
        exit_code = 1
        try:
            print("WARNING: this tool opens the serial port directly. The ROS stage node "
                  "(zaber_stage_node_v2.py) must NOT be running.", flush=True)
            print(f"{SCRIPT_VERSION}  {'SIM (no hardware)' if a.sim else 'port ' + a.port}", flush=True)
            self.ftdi_latency_ms = None if a.sim else read_ftdi_latency(a.port)
            if not a.sim:
                if self.ftdi_latency_ms is None:
                    print("FTDI latency_timer: not readable (check /sys/bus/usb-serial/devices/*/latency_timer)",
                          flush=True)
                elif self.ftdi_latency_ms > 1:
                    print(f"WARNING: FTDI latency_timer = {self.ftdi_latency_ms} ms (not 1 ms): each serial request "
                          f"takes ~{self.ftdi_latency_ms} ms longer; the log rate will drop. See README.", flush=True)
                else:
                    print("FTDI latency_timer = 1 ms", flush=True)
            self.stage.connect()
            lmax = min(self.stage.limit_max.values())
            lo, hi = a.lim
            if not (0.0 <= lo < hi <= lmax):
                raise SystemExit(f"--lim {lo:g} {hi:g} must satisfy 0 <= lo < hi <= limit.max = {lmax:.3f} mm")
            self.lim = (lo, hi)
            print(f"limit.max x={self.stage.limit_max['x']:.3f} y={self.stage.limit_max['y']:.3f} mm; "
                  f"target clamp [{lo:g}, {hi:g}] mm; speed {a.speed:g} mm/s"
                  + (f", accel {a.accel:g} mm/s^2" if a.accel else ", accel = device setting"), flush=True)
            self.open_files()
            self.logger = threading.Thread(target=self.logger_loop, name="logger", daemon=True)
            self.logger.start()
            if a.no_home:
                # moves allowed only if both axes report homed AND neither reports the WR flag (no reference)
                s0 = self.latest_after(self.now(), timeout=2.0)
                fl = dict(self.flags)
                api_homed = self.stage.is_homed()
                self.homed = api_homed and s0 is not None and not any(f == "WR" for f in fl.values())
                print(f"--no-home: is_homed={api_homed}, warning flags x={fl['x'] or '?'} y={fl['y'] or '?'} -> "
                      + ("moves allowed" if self.homed else "NOT homed: moves refused until 'h'"), flush=True)
                self.print_pos()
            else:
                self.do_home()

            # stdin is read in a helper thread so that the main thread stays responsive to Ctrl+C
            def reader():
                for ln in sys.stdin:
                    self.lines.put(ln)
                self.lines.put(None)
            threading.Thread(target=reader, name="stdin", daemon=True).start()
            print("type help for commands", flush=True)
            while True:
                print("> ", end="", flush=True)
                while True:
                    try:
                        ln = self.lines.get(timeout=0.1)
                        break
                    except queue.Empty:
                        continue
                if ln is None:
                    print("\nstdin closed: quitting", flush=True)
                    reason = "stdin_eof"
                    break
                if not self.handle(ln):
                    reason = "quit"
                    break
            self.stopping = True
            exit_code = 0
        except EOFError:
            self.stopping = True
            print("\nstdin closed during a sequence: stopping", flush=True)
            reason = "stdin_eof"
            exit_code = 0
        except KeyboardInterrupt:
            self.stopping = True
            print("\nCtrl+C: stopping both axes and saving ...", flush=True)
            reason = "ctrl_c"
            exit_code = 0
        except SystemExit as e:
            self.stopping = True
            print(f"ERROR: {e}", flush=True)
            reason = f"error: {e}"
        except Exception as e:
            self.stopping = True
            print(f"ERROR: {type(e).__name__}: {e}", flush=True)
            reason = f"error: {type(e).__name__}: {e}"
        self.shutdown(reason)
        return exit_code

    def shutdown(self, reason):
        # from here on further signals are ignored (self.stopping is True); also ignore them at OS level
        for name in ("SIGINT", "SIGTERM", "SIGBREAK"):
            if hasattr(signal, name):
                try:
                    signal.signal(getattr(signal, name), signal.SIG_IGN)
                except (ValueError, OSError):
                    pass
        try:
            if self.stage is not None and (self.a.sim or getattr(self.stage, "conn", None) is not None):
                self.stage.stop()
        except Exception as e:
            print(f"stop failed: {e}", flush=True)
        self.stop_evt.set()
        if self.logger is not None:
            self.logger.join(timeout=3.0)
        t_end = self.now()
        with self.state_lock:
            self._finalise("shutdown", self.latest)
        self.write_done_targets()
        with self.files_lock:
            for f in (self.f_s, self.f_t):
                if f is not None:
                    f.flush()
                    os.fsync(f.fileno())
                    f.close()
            have_files = self.f_s is not None
            self.f_s = self.f_t = None
        try:
            self.stage.close()
        except Exception as e:
            print(f"close failed: {e}", flush=True)
        if have_files:
            span = (self.t_last - self.t_first) if self.n_samples > 1 else 0.0
            rate = (self.n_samples - 1) / span if span > 0 else 0.0
            meta = {
                "script_version": SCRIPT_VERSION, "base_files": BASE_FILES, "sim": self.a.sim,
                "port": "SIM" if self.a.sim else self.a.port, "speed_mmps": self.a.speed,
                "accel_mmps2": self.a.accel, "lim_mm": list(self.lim), "limit_max_mm": self.stage.limit_max,
                "rate_hz_requested": self.a.rate, "rate_hz_achieved_mean": round(rate, 3),
                "homed": self.homed, "home_at_start": not self.a.no_home,
                "start_time": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(self.t0_wall)),
                "end_time": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(self.t0_wall + t_end)),
                "duration_s": round(t_end, 3), "samples": self.n_samples, "targets": self.n_targets,
                "read_errors": self.n_read_err, "sequences": self.sequences, "ftdi_latency_ms": getattr(self, "ftdi_latency_ms", None),
                "end_reason": reason, "tag": self.a.tag,
                "skip_mm": SKIP_MM, "arrive_tol_mm": ARRIVE_TOL_MM, "arrive_hold_s": ARRIVE_HOLD_S,
                "logger_cycles": self.n_cycles, "overruns_gt70pct": self.n_overruns, "late_reanchored": self.n_late,
                "cycle_max_ms": round(self.cycle_max_ms, 2), "overrun_frac": OVERRUN_FRAC,
                "parallel_xy_requests": True, "sim_req_ms": self.a.sim_req_ms if self.a.sim else None,
                "last_warning_flags": self.flags,
                "files": {"samples": os.path.basename(self.p_samples),
                          "targets": os.path.basename(self.p_targets)},
            }
            with open(self.p_meta, "w") as f:
                json.dump(meta, f, indent=2)
            print(f"samples: {self.n_samples}  achieved log rate {rate:.1f} Hz (requested {self.a.rate:g}); "
                  f"overruns (> {OVERRUN_FRAC:.0%} of period) {self.n_overruns}, max cycle {self.cycle_max_ms:.1f} ms",
                  flush=True)
            print(f"saved:\n  {self.p_samples}\n  {self.p_targets}\n  {self.p_meta}", flush=True)
        print("port closed", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--speed", type=float, default=10.0, help="per-move velocity [mm/s] (default 10, max 100)")
    ap.add_argument("--accel", type=float, default=None,
                    help="per-move acceleration [mm/s^2] (default: device setting, 500 at bring-up)")
    ap.add_argument("--rate", type=float, default=20.0, help="log rate [Hz] (default 20)")
    ap.add_argument("--lim", type=float, nargs=2, default=[0.0, 50.0], metavar=("LO", "HI"),
                    help="target clamp [mm] (default 0 50; setup_run xy_lim is 1 49)")
    ap.add_argument("--no-home", action="store_true", help="do not home at start")
    ap.add_argument("--outdir", default="./xy_goto_logs")
    ap.add_argument("--tag", default="", help="free text added to the file names")
    ap.add_argument("--x-device", type=int, default=1)
    ap.add_argument("--y-device", type=int, default=2)
    ap.add_argument("--sim", action="store_true", help="simulated stage, no hardware")
    ap.add_argument("--sim-req-ms", type=float, default=6.0,
                    help="--sim: time per serial request [ms] (6 = FTDI latency 1 ms, 16 = default latency)")
    a = ap.parse_args()
    if not (0.0 < a.speed <= MAXSPEED_MMPS):
        ap.error(f"--speed must be in (0, {MAXSPEED_MMPS:g}] mm/s")
    if a.accel is not None and not (0.0 < a.accel <= 500.0):
        ap.error("--accel must be in (0, 500] mm/s^2")
    if not (1.0 <= a.rate <= 200.0):
        ap.error("--rate must be in [1, 200] Hz")
    stage = FakeZaberXY(req_ms=a.sim_req_ms) if a.sim else ZaberXY(a.port, a.x_device, a.y_device)
    app = XYGoto(a, stage)
    app.lim = tuple(a.lim)
    code = app.run()
    sys.stdout.flush()
    # os._exit avoids a hang/fatal error at interpreter exit while the daemon stdin thread is blocked in a read
    os._exit(code)


if __name__ == "__main__":
    main()
