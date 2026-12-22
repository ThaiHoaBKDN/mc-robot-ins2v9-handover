# tbh_mc: MC robot (magnetic wall-climbing tracked robot)

Working folder for the MC robot on the NUC (NUC) (Ubuntu, ROS 2 Jazzy, `ROS_DOMAIN_ID=63`).

**Purpose:** one clean place for the runtime scripts, config, firmware reference and logs. Phase 3a only *copied* the files that were live in `~/test`. The control logic, gains, allocation, rates, topics and message formats are unchanged. The originals in `~/test`, `~/Arduino` and `~/ros2_ws` were not touched and stay usable until the bench test passes.

Migration and progress logs are kept on the NUC (not in this handover).

## Folder map

```
~/tbh_mc/
├── src/common/zerokey_bridge.py   ZeroKey ECD (SignalR) -> /zerokey/*      (was ~/test/zerokey_signalr_bridge.py)
├── src/common/arduino_bridge.py   /motor_pwm -> serial "L,R\n" -> Arduino  (was ~/test/simulink_simple.py)
├── src/mc/heading_hold.py         IMU heading hold for LOGV runs            (was ~/test/zk_heading_hold.py)
├── src/mc/zk_diag.py              recorder / analyzer / keyboard teleop     (was ~/test/zk_diag.py)
├── config/robot.yaml              ECD IP, ports, MAC, Arduino port/baud/neutral (+ documentation values)
├── config/secrets.yaml            ECD credentials (git-ignored, chmod 600)
├── config/xsens_mti_node.reference.yaml   reference copy; the driver still uses its own file in ~/ros2_ws
├── firmware/mc_motor_controller/mc_motor_controller.ino   reference copy of the flashed firmware (was sketch_apr29a.ino)
├── tools/deadband_test.py         breakaway/deadband test over serial (gave db=47)
├── tools/zk_battery_check.py      ECD REST: battery of all ZeroKey devices
├── tools/zk_live_plot.py          live ZX plot without ROS             (was ~/test/zerokey_zx_plot.py)
├── launch/run_mc.sh               opens T1–T3 in gnome-terminal tabs (or prints them)
├── launch/README_run.md           T4 / T5 commands
├── logs/zk_logs/  logs/hold_logs/ run output (git-ignored)
├── docs/                          this file (MIGRATION_3a.md and PROGRESS.md are on the NUC only)
├── README.md                      short entry point / quick start
├── CLAUDE.md                      rules for AI agents working in this folder
└── _inventory/                    phase-1 read-only inventory of the NUC
```

## Run procedure

Details and exact commands: [../launch/README_run.md](../launch/README_run.md).

| Terminal | What | Command |
|---|---|---|
| T1 | Xsens IMU | `ros2 launch xsens_mti_ros2_driver xsens_mti_node.launch.py` |
| T2 | Arduino bridge | `python3 ~/tbh_mc/src/common/arduino_bridge.py` |
| T3 | ZeroKey bridge | `python3 ~/tbh_mc/src/common/zerokey_bridge.py` |
| T4 | Recorder | `cd ~/tbh_mc/src/mc && python3 zk_diag.py record --tag <tag> --insmode N --fw "<fw>" --note "..."` |
| T5 | Heading hold | `cd ~/tbh_mc/src/mc && python3 heading_hold.py [args] \| tee ~/tbh_mc/logs/hold_logs/console_$(date +%H%M%S).txt` |

T1–T3: `~/tbh_mc/launch/run_mc.sh`. Every terminal first runs `source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=63`.

RC transmitter:
- **CH5** = mode. Down = AUTO, which means the Arduino takes PWM from serial.
- **CH6** = kill switch. Keep a hand on it at all times in AUTO.
- **Simulink must be OFF** while `heading_hold.py` or `zk_diag --teleop` runs. Otherwise two publishers write `/motor_pwm`.

## Console messages

Since phase 3a.1, every comment, docstring, help text and console message in `src/` and `tools/` is in English. The old copies in `~/test` still print Korean or Vietnamese.

| Script | Key messages |
|---|---|
| arduino_bridge.py | `✅ Arduino connected`, `Waiting for /motor_pwm`, `❌ Arduino connection failed: <err>` |
| zerokey_bridge.py | `✅ Token received`, `✅ Endpoint ID received [...]`, `✅ ZeroKey hub connection open`, `⚠️ ZeroKey hub connection closed`. The stdout sample line `[<ts>] \|I\| rf_cmd_update_position: Node: ... ts: ...` is **unchanged** |
| heading_hold.py / zk_diag.py | English console text and `analyze` reports. Verdicts: `PASS`, `SAWTOOTH REMAINS`, `IMPROVED BUT STILL PRESENT`, `FEW JERKS ...`, `NOT ENOUGH DATA ...` |

CSV columns, the keys in `meta.txt` / `phases.txt`, phase names, topic names and ROS node names did not change. Old and new logs have the same format. However, `report.txt` from `zk_diag analyze` is now in English, while old reports are in Vietnamese.

## Topics, nodes and ports

| | ZeroKey bridge | Xsens IMU | Arduino bridge | Heading hold | zk_diag |
|---|---|---|---|---|---|
| Node | `zerokey_signalr_bridge` | `xsens_mti_node` | `simulink_bridge` | `zk_heading_hold` | record node |
| Publishes | `/zerokey/position` PointStamped, `/zerokey/orientation` QuaternionStamped (w,x,y,z), `/zerokey/vel` TwistStamped, `/zerokey/timestamp` String, `/zerokey/seq` `/zerokey/ins_seq` `/zerokey/flag` `/zerokey/ins_state` `/zerokey/us_state` Int32. Frame `zerokey_map`, reliable, depth 10 | `/imu/data` Imu, `/imu/acceleration`, `/imu/angular_velocity`, `/filter/quaternion`, euler, mag, … | — | `/motor_pwm` Point (x=L, y=R PWM µs, z=0) | `/motor_pwm` Point, only with `--teleop` |
| Subscribes | (SignalR hub, not ROS) | — | `/motor_pwm` Point | `/imu/data` (sensor QoS), `/zerokey/position` (reliable) | all `/zerokey/*`, `/imu/data`, `/motor_pwm` |
| I/O | REST `http://<ecd_ip>:5000/v3/`, hub `http://<ecd_ip>:33001/hubs/eventHub`, MAC filter | `/dev/serial/by-id/usb-Xsens_MTi_USB_Converter_<SERIAL>-if00-port0` (scan_for_devices) | `/dev/serial/by-id/usb-Arduino_<SERIAL>-if00` (→ ttyACM0), 115200, `"L,R\n"` | — | — |
| Rate | ECD MaxUpdateRate 20 Hz | 100 Hz | event-driven (forwards everything) | 25 Hz | teleop `--rate` (default 100, **use 20**) |
| Output | stdout line per sample (ZeroKey log format) | — | — | `logs/hold_logs/YYYYMMDD_HHMMSS_hold/{hold_log.csv, phases.txt}` | `logs/zk_logs/YYYYMMDD_HHMMSS_<tag>/{meta.txt, zk_*.csv, imu.csv, pwm.csv[, cmd.csv]}` |

Firmware pins: CH1 steer = pin 2, CH3 throttle = 3, CH5 mode = 4, CH6 kill = 5, motors on pins 9/10.

## Config files

| File | Read by | Content |
|---|---|---|
| `config/robot.yaml` | zerokey_bridge (`zerokey.*`), arduino_bridge (`arduino.*`), deadband_test (`arduino.port/baud`), zk_battery_check + zk_live_plot (`zerokey.ecd_ip`) | ECD IP <ECD_IP>, REST port 5000, hub port 33001, target MAC, Arduino by-id port, 115200, neutral 1500. `allocation` (P=400, db=47, eps=20, turncap=1) and `ros.domain_id` (63) are **documentation only** |
| `config/secrets.yaml` | zerokey_bridge | `zerokey_ecd.auth_id / auth_secret`. Git-ignored, mode 600 |

If a config file is missing, each script prints `[config] WARNING ...` on stderr and uses its old built-in value. Note that the old Arduino fallback port is `/dev/ttyACM0`, not the by-id path.

`heading_hold.py` and `zk_diag.py` do not read config. Their only change is the `--outroot` default.

## Known issues

1. **No rate limit and no firmware watchdog.** `arduino_bridge.py` forwards every `/motor_pwm` message. The firmware reads one line per loop and has no serial watchdog. At 100 Hz the Arduino's 64-byte RX buffer can overflow. A cut line such as `1500,150` then becomes `constrain(150,1000,2000)=1000`, which drives **one track at full reverse**. If the bridge dies, the Arduino keeps the last PWM it received.
   - **Do not use `zk_diag --teleop` at the default 100 Hz. Use `--rate 20`.**
   - `heading_hold` sends at 25 Hz, which is lower but still above the worst-case Arduino loop rate (~16–45 Hz).
   - Always have the CH6 kill switch ready.
2. **`allocate(V,W)` is duplicated 4 times:** Simulink `calc_pwm_v2`, `heading_hold.py`, `zk_diag.py`, and the firmware (`mc_motor_controller.ino`). All use P=400, db=47, eps=20, turncap=1. A change in one place must be copied by hand to the other three.
3. **Old scripts with an older ECD IP are stale:** `~/test/zerokey_xy_plot.py`, and `~/zerokey-linefollow/*`. Use the IP in `config/robot.yaml`.
4. Run tags get reused, for example `logv_ins0_hold1` five times on 2026-11-10. The zk_diag and hold runs are paired only by their start time. A unified run name is planned for a later phase.
5. `arduino_bridge.py` sends the hard-coded string `1500,1500` on Ctrl+C. It does not use `neutral` from config, and it sends nothing on other exits. This will be fixed together with the bridge safety work in phase 3d.
6. The ECD default credentials are still in the code fallbacks and in `_inventory/INVENTORY_NUC.md`. **Remove them before any push to a remote.**
