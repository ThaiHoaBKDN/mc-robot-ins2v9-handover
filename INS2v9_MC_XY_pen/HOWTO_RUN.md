# HOWTO_RUN: INS2v9, MC + XY pen (robot + Zaber XY stage + pen servo)

© AI Field Robotics Laboratory, CNU – unpublished results, do not cite/reuse. See `LICENSE`.

Model: `Tracked_UGV_ZeroKey_INS2v9_20261207.slx`, revision 2.505 (MATLAB / Simulink **R2024b**; do not open and save it in a
newer release). **You edit one file: `setup_run.m` of this folder** (8 short sections). Gains and thresholds are in
`params_internal.m` (do not change). Full procedure, safety and results: handover document
`docs/Magnetic_Robot_Handover_EN_v5_20261222.pdf`. Every logged signal: `SIGNALS.md`.

## 1. Robot computer (NUC), 5 terminals in this order

Every terminal starts with `source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=63`.
`<SERIAL>` = FTDI serial of the Zaber cable (`ls /dev/serial/by-id/`).

| T | Command | OK when |
|---|---|---|
| TS | FTDI latency 1 ms (once after each USB plug-in): `DEV=$(basename $(readlink -f /dev/serial/by-id/usb-FTDI_FT232R_USB_UART_<SERIAL>-if00-port0)); echo 1 \| sudo tee /sys/bus/usb-serial/devices/$DEV/latency_timer`, then `cd ~/tbh_mc/xy_stage && source .venv/bin/activate` and `python3 zaber_stage_node_v2.py --ros-args -p port:=/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_<SERIAL>-if00-port0` | `Homing done` (start TS first and wait) |
| T1 | `source ~/ros2_ws/install/setup.bash` then `ros2 launch xsens_mti_ros2_driver xsens_mti_node.launch.py` | `/imu/data` about 100 Hz |
| T2 | `cd ~/tbh_mc/src/common && python3 arduino_bridge_pen.py` | Arduino connected; pen UP |
| T3 | `source ~/ros2_ws/install/setup.bash` then `python3 ~/tbh_mc/src/common/zerokey_bridge.py` | `pf: 43` lines |
| TP | `cd ~/tbh_mc/xy_stage && python3 pen_logic_node.py --ros-args -p sim_version:=v9 -p centre_x:=25.4 -p centre_y:=25.4 -p xy_rate:=30.0` | first log line `pen_logic sim_version v9 ...`, no error; pen UP |

The pen node is `pen_node/pen_logic_node.py` of this folder (copy it to `~/tbh_mc/xy_stage/` on the NUC).
`sim_version:=v9` is required; give every `--ros-args` number as a float (`30.0`).
Without the pen (stage compensation only): do not start TP.
Do not use `launch/run_mc.sh` (it starts the old `arduino_bridge.py` on the same port as T2).

## 2. Control PC (MATLAB R2024b)

```matlab
% close any other MC model; only THIS folder on the MATLAB path
cd('<clone>/INS2v9_MC_XY_pen')
clear setup_run params_internal xy_pen_ctrl_step_v7
which setup_run          % must print the setup_run.m of this folder
setenv('ROS_DOMAIN_ID', '63')   % without it the model gets no ROS data
setup_run                % summary: xy_enable 1, centre [25.4 25.4] mm, rate 30 mm/s, pen from target WP 2, TP line
open_system('Tracked_UGV_ZeroKey_INS2v9_20261207')
```

A **path guard** (in `setup_run.m` and the model InitFcn) stops the Run before anything is sent if `setup_run` or
`params_internal` resolve outside this folder.

## 3. Run

1. ZeroKey pf = **43** in T3 (ins_state 4, us_state 3). If not: MANUAL, drive the robot sideways along the wall until 43.
   pf 3x = heading not initialised: do not run.
2. Robot still for at least 1 s. RC CH6 up, CH5 AUTO.
3. Simulink **Run**. Start → WP1: stage at the centre, pen UP (nothing drawn). WP1 → WP2: pen DOWN, the stage keeps the pen
   on the line. WP2 turn: pen UP. The model stops itself 2 s after the last WP.
4. **Ctrl+C in TS** stops the stage node.
5. Log: `logs/<YYYYMMDD_HHMMSS>/` in this folder (`run.csv`, `run.mat`, `fields.csv`, `config.json`, `setup_run_copy.m`,
   `error_stats_pen_centre.csv`, post-run figures in `plots/` with `plots/CAPTIONS.md`).

**Stop order:** CH6 kill (motors neutral, pen UP) → **STOP the model** → only then release CH6 → Ctrl+C in TS.
CH6 does not stop Simulink, does not reset its integrators and does not stop the stage.

## 4. Settings as delivered (`setup_run.m`)

| Section | Setting | Value |
|---|---|---|
| 2 | `U.WP` [p1 p2] m (p1 = height, p2 = horizontal, + left) | `[0.2 1.0; 0.2 -1.5]` (one 2.5 m drawn leg) |
| 3 | `U.use_pos_filter` | 1 (p_hat feeds the controller and the stage) |
| 3b | `U.tag_offset` [fwd left] m | `[0.16425 -0.00129]` |
| 4 | `U.v_max_run` | 0.080 m/s |
| 5 | `U.safety_preset` | `'test'` |
| 6 | `U.turn_u_run_us` / `U.turn_t_lead_s` / `U.crab_ff_deg` | 140 / 0.20 / 2.5 |
| 6b | `U.live_plots` | `'off'` |
| 7 | `U.pacing_check` | `'warn'` |
| 8 | `U.xy_enable` / `U.r_pen0` / `U.xy_stage_c` / `U.xy_lim` / `U.xy_rate` / `U.xy_first_wp` | 1 / `[0.02467 0.00204]` m / `[25.4 25.4]` mm / `[0 50]` mm / 30 mm/s / 2 |

Change only `U.WP` (section 2) for a normal run; keep row 1 = `[0.2 1.0]` (the Goto_Start target is fixed at this point
inside the model). Keep every point inside the ZeroKey area of the wall: past the wall edge the robot falls.
`U.xy_enable = 0` runs the robot without the stage (no `/stage/target_pos`, TS and TP not needed).

## 5. Model in short

Robot control: 100 Hz fixed step (ode4), real-time pacing, `/motor_pwm` 20 Hz. ZeroKey INSMODE 2 gives position, speed,
heading and rate; position filter → p_hat → robot centre. Mission: Wait_Ready → Goto_Start → Turning ⇄ Line_Tracking → Stop.
Line law 'traj' (K_x 0.8, K_y 2, K_θ 3.0), heading-rate loop PID3 (P 2, I 0.5), K_yaw 0.3, in-place turns (180° clockwise,
corner hold, 25 s turn watchdog), speed loop, `calc_pwm_v2`. PWM is held neutral when not READY, on faults, stale ZeroKey,
mission done, pacing stop or turn timeout (`ig_reason` in the log).

**XY_PenCtrl** (block `XY_PenCtrl/xy_pen_ctrl`, code `xy_pen_ctrl_step_v7.m`, every 0.01 s): from p_hat and ψ it computes
the stage target s* that puts the pen on the current segment during Line_Tracking (from target WP `xy_first_wp` on); in every
other mode s* = stage centre. Then clamp to `xy_lim` and rate limit `xy_rate`. Stage axes: X = robot forward, Y = robot left.
Publishes `/stage/target_pos` (geometry_msgs/Point, mm) at 20 Hz; `/stage/pos` is logged only. Robot control does not use
any stage signal. Log columns: `s_star_X/Y`, `s_cmd_X/Y`, `xy_clamped`, `stage_pos_X/Y`, `stage_pos_new`, `stage_pos_age`,
`xy_enable`.

Pen node rule: pen DOWN while the stage target is off the centre in a Line episode; UP when the target ramps back to the
centre and the tracks are not both forward.
