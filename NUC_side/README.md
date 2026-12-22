# NUC side (ROS 2 Jazzy, Ubuntu 24.04)

Python nodes, tools and Arduino sketches that run on the NUC next to the Simulink models in this repo.
Collected from the copies kept on the PC. **The NUC may hold newer versions** (see "Source and date").

Redacted for handover: ZeroKey ECD login (`<see config/secrets.yaml on the NUC>`), ECD IP (`<ECD_IP>`),
tag MAC (`<TAG_MAC>`), USB serial numbers in `/dev/serial/by-id/...` (`<SERIAL>`), host name.
Fill them in `config/robot.yaml` and `config/secrets.yaml` (not in git) before use.

## Terminal map (all with `ROS_DOMAIN_ID=63`)
| Terminal | File | Role |
|---|---|---|
| TS | `xy_stage/zaber_stage_node_v2.py` (+ `xy_stage_common.py`) | Zaber XY stage node: `/stage/target_pos` (mm) -> stage, publishes `/stage/pos`. Set FTDI latency 1 ms first. Used by INS2v9 (MC + XY pen) |
| T1 | **not included** (Xsens MTi ROS 2 driver, see below) | IMU |
| T2 | `src/common/arduino_bridge.py` | `/motor_pwm` (20 Hz) -> Arduino -> ESCs |
| T2 (pen, draft) | `pen/arduino_bridge_pen.py` | T2 + pen servo command; with `pen/mc_motor_controller_pen/` sketch |
| T3 | `src/common/zerokey_bridge.py` | ZeroKey ECD (REST + SignalR) -> ROS 2 |
| T4 | `src/mc/zk_diag.py` | ZK logging / diagnosis (`--teleop` only with `--rate 20`) |
| T5 | `src/mc/heading_hold.py` | Xsens heading-hold test. **Never together with Simulink** |
| TP | `../INS2v9_MC_XY_pen/pen_node/pen_logic_node.py` | Pen up/down logic for INS2v9 |
| - | `launch/run_mc.sh`, `launch/README_run.md` | Start commands and expected console messages |
| - | `tools/` | `deadband_test.py`, `zk_battery_check.py`, `zk_live_plot.py`, `zk_heading_monitor.py` (in `src/mc`) |
| - | `xy_tools/xy_goto.py` | Stand-alone stage go-to tool. Never on the serial port together with the stage node |
| - | `firmware/mc_motor_controller/` | Arduino sketch flashed on the robot |
| - | `pen/pen_servo_calib/`, `pen/pen_bench_test.py` | Pen servo bench tools (draft) |

## Source and date
| Folder | Taken from | Date |
|---|---|---|
| `src/`, `tools/`, `firmware/`, `config/`, `launch/`, `docs/`, `README_tbh_mc.md` | PC read-only mirror of NUC `~/tbh_mc` | 2026-11-17 |
| `xy_stage/` | copy from the NUC for the pen-servo study | 2026-12-05 |
| `pen/` | drafts written on the PC (bridge, bench test) | 2026-12-07, **draft, check against the NUC** |
| `pen/mc_motor_controller_pen/` | MC + XY pen Arduino sketch from the owner (`mc_motor_controller_pen_261208`): measured servo angles PEN_DOWN 7 deg, PEN_UP 30 deg | 2026-12-08 |
| `xy_tools/xy_goto.py` | XY go-to tool written on the PC | 2026-12-03 |

## Missing (get from the NUC)
- Xsens MTi ROS 2 driver used for T1 (workspace `~/ros2_ws`).
- Any NUC file changed after the dates above (`~/tbh_mc` git log), and `config/secrets.yaml`.
