# SIGNALS: INS2v9 signal list

Model `Tracked_UGV_ZeroKey_INS2v9_20261207.slx` (log: 222 columns). Units and descriptions come from `runlog_fields_v6.m` (single source of truth of the run log).
Regenerate this file after any change of the logging or the bus wiring.

## Architecture

Each top-level subsystem has one input `SYS_BUS` (bus of all group buses) and one output `<group>_bus` (BusCreator `BC_*`).
Inside a subsystem, long connections use LOCAL Goto/From blocks (TagVisibility local, tag = signal name).
Coordinates: wall plane p1 = world z (height, + = ceiling), p2 = world x (horizontal, + = left facing the wall);
heading theta / psi / yaw = angle from the p1 axis toward the p2 axis [rad]. Controller position p1_ctl / p2_ctl = robot centre.

| Group bus | Produced by | Main blocks |
|---|---|---|
| `ROS_IO_bus` | ROS_IO | Subscribe /zerokey/*, /imu/data, /stage/pos; Publish /motor_pwm |
| `ZK_Input_PF_bus` | ZK_Input_PF | ZK_gate, plane_project, heading_src, PF_filter, tag_offset, ZK_att, ZK_aux |
| `Mission_Chart_bus` | Mission_Chart | Chart, waypoint_manager, Goto_Start_Position_Mode, Stop_Destination_Mode |
| `Line_Tracking_bus` | Line_Tracking | Line_Tracking_Mode (traj law) |
| `Turn_Control_bus` | Turn_Control | Turning_Straight_Mode, PID3_heading, turn_w_guard, turn_ctrl, turn_track_fb |
| `Speed_Loop_bus` | Speed_Loop | vcmd_smoother, speed_controller, lpf_w |
| `Guards_bus` | Guards | input_guard, ARM, zk_vel_watchdog, pacing_check |
| `PWM_Out_bus` | PWM_Out | calc_pwm_v2, pwm_hold_apply |
| `XY_PenCtrl_bus` | XY_PenCtrl | xy_pen_ctrl (xy_pen_ctrl_step_v7.m) |

## Logged signals (run.csv, 222 columns after `time`, RL_Mux order)

| # | Signal (bus element) | run.csv column(s) | Unit | Group bus | Source block | Description |
|---|---|---|---|---|---|---|
| 1 | `x` | `zk_x` | m | ROS_IO_bus | ROS_IO/SS_x | ZeroKey world x (horizontal, + = left) |
| 2 | `y` | `zk_y` | m | ROS_IO_bus | ROS_IO/SS_y | ZeroKey world y (+ = out of the wall) |
| 3 | `z` | `zk_z` | m | ROS_IO_bus | ROS_IO/SS_z | ZeroKey world z (+ = ceiling) |
| 4 | `x_dot` | `zk_vx` | m/s | ROS_IO_bus | ROS_IO/SS_x_dot | ZeroKey velocity x |
| 5 | `y_dot` | `zk_vy` | m/s | ROS_IO_bus | ROS_IO/SS_y_dot | ZeroKey velocity y |
| 6 | `z_dot` | `zk_vz` | m/s | ROS_IO_bus | ROS_IO/SS_z_dot | ZeroKey velocity z |
| 7 | `quat_w` | `zk_qw` | - | ROS_IO_bus | ROS_IO/SS_quat_w | ZeroKey quaternion w |
| 8 | `quat_x` | `zk_qx` | - | ROS_IO_bus | ROS_IO/SS_quat_x | ZeroKey quaternion x |
| 9 | `quat_y` | `zk_qy` | - | ROS_IO_bus | ROS_IO/SS_quat_y | ZeroKey quaternion y |
| 10 | `quat_z` | `zk_qz` | - | ROS_IO_bus | ROS_IO/SS_quat_z | ZeroKey quaternion z |
| 11 | `qw` | `imu_qw` | - | ROS_IO_bus | ROS_IO/SS_qw | IMU quaternion w (source of the heading) |
| 12 | `qx` | `imu_qx` | - | ROS_IO_bus | ROS_IO/SS_qx | IMU quaternion x |
| 13 | `qy` | `imu_qy` | - | ROS_IO_bus | ROS_IO/SS_qy | IMU quaternion y |
| 14 | `qz` | `imu_qz` | - | ROS_IO_bus | ROS_IO/SS_qz | IMU quaternion z |
| 15 | `acc_x` | `imu_ax` | m/s^2 | ROS_IO_bus | ROS_IO/SS_acc_x | IMU acceleration x (to check the gravity direction) |
| 16 | `acc_y` | `imu_ay` | m/s^2 | ROS_IO_bus | ROS_IO/SS_acc_y | IMU acceleration y |
| 17 | `acc_z` | `imu_az` | m/s^2 | ROS_IO_bus | ROS_IO/SS_acc_z | IMU acceleration z |
| 18 | `ang_vel_x` | `imu_gx` | rad/s | ROS_IO_bus | ROS_IO/SS_ang_vel_x | IMU angular rate x |
| 19 | `ang_vel_y` | `imu_gy` | rad/s | ROS_IO_bus | ROS_IO/SS_ang_vel_y | IMU angular rate y |
| 20 | `ang_vel_z` | `imu_gz` | rad/s | ROS_IO_bus | ROS_IO/SS_ang_vel_z | IMU angular rate z (about the top-plate normal); w feedback only with zk_xsens |
| 21 | `p1` | `p1` | m | ZK_Input_PF_bus | ZK_Input_PF/plane_project (out 1) | plane axis 1 = height (= zk_z) |
| 22 | `p2` | `p2` | m | ZK_Input_PF_bus | ZK_Input_PF/plane_project (out 2) | plane axis 2 = horizontal (= zk_x) |
| 23 | `p1_dot` | `p1_dot` | m/s | ZK_Input_PF_bus | ZK_Input_PF/plane_project (out 3) | plane axis 1 velocity |
| 24 | `p2_dot` | `p2_dot` | m/s | ZK_Input_PF_bus | ZK_Input_PF/plane_project (out 4) | plane axis 2 velocity |
| 25 | `n_off` | `n_off` | m | ZK_Input_PF_bus | ZK_Input_PF/plane_project (out 5) | wall-normal offset (= zk_y). Should be constant |
| 26 | `yaw` | `psi` | rad | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 1) | in-plane heading. Angle from the p1 axis toward the p2 axis |
| 27 | `u` | `u_body` | m/s | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 2) | body forward speed (v feedback of Sum3) |
| 28 | `v` | `v_body` | m/s | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 3) | body lateral speed (slip indicator) |
| 29 | `mode` | `mode_goto_start` `mode_turning` `mode_line` `mode_stop` | 0/1 | Mission_Chart_bus | Mission_Chart/mode_flags | the 4 Stateflow mode flags |
| 30 | `wp_idx` | `wp_idx` | - | Mission_Chart_bus | Mission_Chart/wp_idx_delay | current waypoint index |
| 31 | `total_wps` | `total_wps` | - | Mission_Chart_bus | Mission_Chart/waypoint_manager (out 3) | total number of waypoints |
| 32 | `WP1` | `wp1_p1` `wp1_p2` | m | Mission_Chart_bus | Mission_Chart/waypoint_manager (out 1) | start point of the current segment (plane coordinates) |
| 33 | `WP2` | `wp2_p1` `wp2_p2` | m | Mission_Chart_bus | Mission_Chart/waypoint_manager (out 2) | target point of the current segment (plane coordinates) |
| 34 | `dist` | `dist_to_wp1` | m | Mission_Chart_bus | Mission_Chart/Goto_Start_Position_Mode (out 3) | remaining distance. Valid only while mode_goto_start==1. 1 before |
| 35 | `dist_2` | `dist_to_wp2` | m | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 3) | along-track distance left (signed). Valid only while mode_line==1. 1 before |
| 36 | `th_err_2` | `th_err_turning` | rad | Turn_Control_bus | Turn_Control/Turning_Straight_Mode (out 4) | angle error. Valid only while mode_turning==1. 1 before |
| 37 | `cross_track_err` | `cross_track_err` | m | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 5) | cross-track error, the quantity of the 1 mm goal. Valid only while mode_line==1 (held otherwise) |
| 38 | `V_command` | `v_cmd` | m/s | Speed_Loop_bus | Speed_Loop/sel_v_cmd | forward speed command |
| 39 | `V_output` | `v_act` | m/s | Speed_Loop_bus | Speed_Loop/sel_u | forward speed measured (= u_body) |
| 40 | `omega_command` | `w_cmd` | 0.1443*rad/s | Turn_Control_bus | Turn_Control/sel_omega_cmd | steering command. omega[rad/s] = w_cmd/0.1443 |
| 41 | `w_output` | `w_act` | 0.1443*rad/s | Turn_Control_bus | Turn_Control/sel_w_act | steering measured = 0.1443 x imu_gz. Same scale as w_cmd, directly comparable |
| 42 | `vr_feedforward` | `vr_ff` | m/s | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 4) | forward speed feed-forward |
| 43 | `left` | `pwm_left` | us | PWM_Out_bus | PWM_Out/calc_pwm_v2 (out 1) | left motor PWM (1100~1900) |
| 44 | `right` | `pwm_right` | us | PWM_Out_bus | PWM_Out/calc_pwm_v2 (out 2) | right motor PWM (1100~1900) |
| 45 | `p_hat` | `p1_hat` `p2_hat` | m | ZK_Input_PF_bus | ZK_Input_PF/PF_filter (out 1) | position estimate (plane coordinates). Raw position before initialisation |
| 46 | `p_raw` | `p1_raw` `p2_raw` | m | ZK_Input_PF_bus | ZK_Input_PF/p_raw_mux | raw ZeroKey position (plane coordinates, = p1, p2) |
| 47 | `pf_innov` | `pf_innov` | m | ZK_Input_PF_bus | ZK_Input_PF/PF_filter (out 2) | /z - p_hat/ of the last new sample |
| 48 | `pf_reject` | `pf_reject` | 0/1 | ZK_Input_PF_bus | ZK_Input_PF/PF_filter (out 3) | 1 if the latest position sample was rejected by the gate |
| 49 | `pf_v_stale` | `pf_v_stale` | 0/1 | ZK_Input_PF_bus | ZK_Input_PF/PF_filter (out 4) | 1 if the velocity has not changed for >= 0.3 s and the substitute (last speed x IMU heading) is active |
| 50 | `ct_raw` | `ct_raw` | m | ZK_Input_PF_bus | ZK_Input_PF/PF_cross_track (out 1) | cross-track error from the raw position (signed, + = left of the path). Valid only while mode_line==1 |
| 51 | `ct_hat` | `ct_hat` | m | ZK_Input_PF_bus | ZK_Input_PF/PF_cross_track (out 2) | cross-track error from p_hat (signed, + = left of the path). Valid only while mode_line==1 |
| 52 | `vel_ok` | `vel_ok` | 0/1 | Guards_bus | Guards/zk_vel_watchdog (out 1) | zk_vel_watchdog: 1 = ZeroKey velocity usable. 0 = speed_controller uses feed-forward only (KP, KI off) |
| 53 | `ig_ready` | `ig_ready` | 0/1 | Guards_bus | Guards/input_guard (out 1) | input_guard: IMU and ZeroKey position both fresh for >= 1 s (latched). Chart leaves Wait_Ready when 1 |
| 54 | `ig_imu_age` | `ig_imu_age` | s | Guards_bus | Guards/input_guard (out 5) | input_guard: time since the last /imu/data message with /q/ >= 0.5 (99 = never) |
| 55 | `ig_zk_age` | `ig_zk_age` | s | Guards_bus | Guards/input_guard (out 6) | input_guard: time since the last non-zero /zerokey/position message (99 = never) |
| 56 | `ig_vel_age` | `ig_vel_age` | s | Guards_bus | Guards/input_guard (out 7) | input_guard: time since the last /zerokey/vel message (99 = never). Logged only |
| 57 | `ig_fault` | `ig_fault` | 0/1 | Guards_bus | Guards/input_guard (out 3) | input_guard: IMU age > 0.5 s after ready. LATCHED until the model is restarted |
| 58 | `ig_zk_stale` | `ig_zk_stale` | 0/1 | Guards_bus | Guards/input_guard (out 4) | input_guard: ZeroKey age > 1.0 s after ready. Clears after 0.5 s of fresh data (age <= 0.5 s) |
| 59 | `pwm_hold` | `pwm_hold` | 0/1 | Guards_bus | Guards/input_guard (out 2) | input_guard: 1 = /motor_pwm forced to 1500/1500 (not ready, fault, zk_stale or not armed) |
| 60 | `pwm_sent` | `pwm_sent_left` `pwm_sent_right` | us | PWM_Out_bus | PWM_Out/pwm_sent_mux | PWM at the Rate Transition input (= sent to /motor_pwm at 20 Hz), after pwm_hold |
| 61 | `armed` | `armed` | 0/1 | Guards_bus | Guards/armed_from_switch | dashboard ARM switch (ARM_const = arm_cmd; v0.2: 1 at every Run, click = DISARM). 0 = PWM neutral and speed integrator reset; the Chart leaves Wait_Ready only when 1 (disarming later does not reset the Chart) |
| 62 | `zg_x` | `zg_x` | m | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 1) | zk_gate_ins2: accepted ZK position x (held between accepted samples; + tau_pred*v if use_pred) |
| 63 | `zg_y` | `zg_y` | m | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 2) | zk_gate_ins2: accepted ZK position y (wall normal, side band) |
| 64 | `zg_z` | `zg_z` | m | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 3) | zk_gate_ins2: accepted ZK position z |
| 65 | `zg_vx` | `zg_vx` | m/s | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 4) | zk_gate_ins2: ZK velocity x of the last accepted sample |
| 66 | `zg_vy` | `zg_vy` | m/s | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 5) | zk_gate_ins2: ZK velocity y of the last accepted sample |
| 67 | `zg_vz` | `zg_vz` | m/s | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 6) | zk_gate_ins2: ZK velocity z of the last accepted sample |
| 68 | `zk_acc_new` | `zk_acc_new` | 0/1 | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 7) | zk_gate_ins2: 1 at the step a new sample (new header stamp) was accepted |
| 69 | `zk_gstate` | `zk_gstate` | - | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 8) | zk_gate_ins2 state: 0 no data, 1 acquire, 2 track, 3 stale, 4 fault |
| 70 | `zk_fault_code` | `zk_fault_code` | - | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 9) | zk_gate_ins2: 0 none, 1 side band (side_fault_n samples), 2 re-acquisition jump > reacq_fault. Latched |
| 71 | `zk_rej_flags` | `zk_rej_flags` | - | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 10) | zk_gate_ins2 reject flags of this step: 1 position gate, 2 implied speed, 4 side band, 8 not plausible (re-acquisition) |
| 72 | `zk_rej_count` | `zk_rej_count` | - | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 11) | zk_gate_ins2: rejected samples since Run |
| 73 | `zk_reacq_count` | `zk_reacq_count` | - | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 12) | zk_gate_ins2: re-acquisitions since Run |
| 74 | `zk_reacq_jump` | `zk_reacq_jump` | m | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 13) | zk_gate_ins2: /p - p_last_valid/ of the last re-acquisition |
| 75 | `zk_acc_rate` | `zk_acc_rate` | 1/s | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 14) | zk_gate_ins2: accepted samples in the last 1 s |
| 76 | `zk_new_rate` | `zk_new_rate` | 1/s | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 15) | zk_gate_ins2: new samples (new header stamp) in the last 1 s |
| 77 | `zk_gate_age` | `zk_gate_age` | s | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 16) | zk_gate_ins2: time since the last accepted sample (99 = never) |
| 78 | `zk_stamp` | `zk_stamp` | s | ZK_Input_PF_bus | ZK_Input_PF/ZK_gate (out 17) | header stamp of the last new /zerokey/position message (NUC ROS time) |
| 79 | `zk_seq` | `zk_seq` | - | ZK_Input_PF_bus | ZK_Input_PF/ZK_aux (out 1) | latest /zerokey/seq (un-stamped, NOT associated with the position sample) |
| 80 | `zk_ins` | `zk_ins` | - | ZK_Input_PF_bus | ZK_Input_PF/ZK_aux (out 2) | latest /zerokey/ins_seq (0/1, un-stamped, not associated) |
| 81 | `zk_pf` | `zk_pf` | - | ZK_Input_PF_bus | ZK_Input_PF/ZK_aux (out 3) | latest 10*ins_state + us_state (43 = normal; un-stamped, not associated) |
| 82 | `zk_dpsi` | `zk_dpsi` | deg | ZK_Input_PF_bus | ZK_Input_PF/ZK_att (out 1) | zk_att_ins2: ZK rotation about the reference world axis since ARM (att_sign applied) |
| 83 | `zk_dtheta_xs` | `zk_dtheta_xs` | deg | ZK_Input_PF_bus | ZK_Input_PF/ZK_att (out 2) | zk_att_ins2: Xsens heading change since ARM |
| 84 | `zk_ddiff` | `zk_ddiff` | deg | ZK_Input_PF_bus | ZK_Input_PF/ZK_att (out 3) | zk_att_ins2: zk_dpsi - zk_dtheta_xs (wrapped) |
| 85 | `zk_offaxis` | `zk_offaxis` | deg | ZK_Input_PF_bus | ZK_Input_PF/ZK_att (out 4) | zk_att_ins2: swing (off-axis) part of the ZK rotation since ARM |
| 86 | `zk_att_warn` | `zk_att_warn` | 0/1 | ZK_Input_PF_bus | ZK_Input_PF/ZK_att (out 5) | zk_att_ins2: /ddiff/ > warn_dpsi_deg or offaxis > warn_off_deg (warning only, no fault) |
| 87 | `zk_axis_id` | `zk_axis_id` | - | ZK_Input_PF_bus | ZK_Input_PF/ZK_att (out 6) | zk_att_ins2: world axis closest to the tag body z at ARM: +-1 x, +-2 y, +-3 z (0 = none yet) |
| 88 | `zk_att_valid` | `zk_att_valid` | 0/1 | ZK_Input_PF_bus | ZK_Input_PF/ZK_att (out 7) | zk_att_ins2: 1 when a reference is held and the quaternion is valid |
| 89 | `ig_reason` | `ig_reason` | - | Guards_bus | Guards/input_guard (out 8) | input_guard_ins2: 0 OK, 1 FAULT IMU, 2 FAULT ZK side, 3 FAULT ZK jump, 4 WP NOT TAUGHT, 5 ZK STALE, 6 ZK RE-ACQUIRING, 7 NOT READY IMU, 8 NOT READY ZK, 9 DISARMED, 10 MISSION DONE, 12 FAULT heading, 14 ZK ORIENTATION STALE, 15 NOT READY ZK orientation, 20 PACING STOP, 21 TURN TIMEOUT |
| 90 | `ig_imu_rate` | `ig_imu_rate` | 1/s | Guards_bus | Guards/input_guard (out 9) | input_guard_ins2: new /imu/data messages in the last 1 s |
| 91 | `wp_taught` | `wp_taught` | 0/1 | Guards_bus | Guards/wp_taught | waypoints_INS2_20261127.m WP_TAUGHT (0 = model refuses to arm) |
| 92 | `tc_W` | `tc_W` | - | Turn_Control_bus | Turn_Control/turn_ctrl (out 1) | turn_ctrl output = W into calc_pwm_v2 (v1: = turn_w_guard output; v2 in Turning: from the v2 law) |
| 93 | `tc_phase` | `tc_phase` | - | Turn_Control_bus | Turn_Control/turn_ctrl (out 2) | turn_ctrl v2 phase: 0 off/pass-through, 1 KICK, 2 RUN, 3 PULSE, 4 HOLD, 5 ENTRY |
| 94 | `tc_u` | `tc_u` | us | Turn_Control_bus | Turn_Control/turn_ctrl (out 3) | turn_ctrl v2 turn-PWM differential, + = CCW (0 when v1 or not turning) |
| 95 | `tc_rate` | `tc_rate` | deg/s | Turn_Control_bus | Turn_Control/turn_ctrl (out 4) | turn_ctrl: rate used by v2 in deg/s = rate_ctrl (Xsens gz with heading xsens; ZK rate with zk / zk_only) |
| 96 | `tc_exit_ok` | `tc_exit_ok` | 0/1 | Turn_Control_bus | Turn_Control/turn_ctrl (out 5) | turn_ctrl: Chart exit permission (v1: 1; v2: /gz/ < r_stop) |
| 97 | `p1_tag` | `p1_tag` | m | ZK_Input_PF_bus | ZK_Input_PF/PF_Demux | controller position BEFORE the tag-offset correction (PF_Switch output, = ZK tag), p1 |
| 98 | `p2_tag` | `p2_tag` | m | ZK_Input_PF_bus | ZK_Input_PF/PF_Demux | controller position BEFORE the tag-offset correction, p2 |
| 99 | `p1_ctl` | `p1_ctr` | m | ZK_Input_PF_bus | ZK_Input_PF/tag_offset (out 1) | controller position = turning centre p_tag - R(psi)*tag_offset, p1 (= p1_tag when tag_offset = [0 0]) |
| 100 | `p2_ctl` | `p2_ctr` | m | ZK_Input_PF_bus | ZK_Input_PF/tag_offset (out 2) | controller position = turning centre, p2 |
| 101 | `rate_ctrl` | `rate_ctrl` | rad/s | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 4) | yaw rate used by turn_ctrl (xsens: imu gz; zk: rate_zk) |
| 102 | `rate_new` | `rate_new` | 0/1 | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 5) | new-sample flag of rate_ctrl (xsens: IMU IsNew; zk: new ZK stamp) |
| 103 | `theta_xs_psi0` | `theta_xs_psi0` | rad | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 6) | Xsens heading, psi0 version (quaternion yaw since Run + psi0; robot assumed facing up) |
| 104 | `theta_xs_grav` | `theta_xs_grav` | rad | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 7) | Xsens heading, gravity version (complementary filter acc + gyro, heading_hold.py law, fwd_axis -90 deg) |
| 105 | `theta_acc` | `theta_acc` | rad | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 8) | accelerometer heading fwd_axis - atan2(ay_f, ax_f) (low-pass 0.3 s) |
| 106 | `gz_bias` | `gz_bias` | rad/s | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 9) | gyro z bias of the still start (frozen at the first rotation) |
| 107 | `theta_zk` | `theta_zk` | rad | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 10) | ZK heading = theta_init + dpsi_zk (jump-filtered), valid when zk_hdg_ok = 1 |
| 108 | `rate_zk` | `rate_zk` | rad/s | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 11) | ZK heading rate: low-passed derivative of unwrapped theta_zk over ZK header stamps |
| 109 | `zk_hdg_ok` | `zk_hdg_ok` | 0/1 | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 12) | theta_zk valid (ZK attitude reference held since ARM) |
| 110 | `hdg_act` | `hdg_act` | - | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 13) | active heading source: 0 Xsens (psi0 or gravity per theta_ref_mode), 1 ZK |
| 111 | `hdg_diff` | `hdg_diff` | deg | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 14) | heading watchdog: controller heading minus the other heading (0 when ZK heading invalid) |
| 112 | `hdg_warn` | `hdg_warn` | 0/1 | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 15) | heading watchdog: /hdg_diff/ > 10 deg |
| 113 | `hdg_fault` | `hdg_fault` | 0/1 | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 16) | heading watchdog FAULT (preset full only, latched) -> input_guard reason 12 |
| 114 | `zk_hdg_rej` | `zk_hdg_rej` | - | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 17) | ZK heading samples held by the jump filter (> 5 deg, not yet confirmed by 2 samples), count |
| 115 | `sel_ids` | `zk_mode` `heading_src_id` `theta_ref_id` `pf_pred_id` | - | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 18) | selectors: zk_mode 2/0; heading_src 0 xsens 1 zk; theta_ref 0 psi0_start 1 gravity; pf_pred 0 zk_vel 1 cmd_along_heading |
| 116 | `vdp_x` | `vdp_x` | m/s | ZK_Input_PF_bus | ZK_Input_PF/zk_vel_src (out 4) | filtered ZK dpos/dt, world x (zk_vel_src; the zk_gate velocity when zk_mode = 0) |
| 117 | `vdp_y` | `vdp_y` | m/s | ZK_Input_PF_bus | ZK_Input_PF/zk_vel_src (out 5) | filtered ZK dpos/dt, world y |
| 118 | `vdp_z` | `vdp_z` | m/s | ZK_Input_PF_bus | ZK_Input_PF/zk_vel_src (out 6) | filtered ZK dpos/dt, world z |
| 119 | `pf_v` | `pf_v1` `pf_v2` | m/s | ZK_Input_PF_bus | ZK_Input_PF/pf_vel_src (out 1) | velocity used by the PF prediction [p1 p2] (zk_vel or cmd_along_heading) |
| 120 | `zk_mode_ok` | `zk_mode_ok` | 0/1 | ZK_Input_PF_bus | ZK_Input_PF/zk_mode_check (out 1) | zk_mode_check: ZK data confirmed to match zk_mode |
| 121 | `zk_mode_n_ins1` | `zk_mode_n_ins1` | - | ZK_Input_PF_bus | ZK_Input_PF/zk_mode_check (out 3) | zk_mode_check: new ZK samples with ins:1 (count) |
| 122 | `w_meas` | `w_meas` | rad/s | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 19) | yaw rate into the speed loop / PID3 (w_act before lpf_w): zk_xsens = imu gz, zk_only = rate_zk |
| 123 | `theta_zk_bodyz` | `theta_zk_bodyz` | rad | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 20) | theta_init + body-z twist of conj(q0)*q since ARM, unwrapped, no jump filter (0 before ARM) |
| 124 | `theta_zk_world` | `theta_zk_world` | rad | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 21) | theta_init + world-axis twist dpsi_zk, wrapped, no jump filter (0 before ARM) |
| 125 | `zk_offaxis_bz` | `zk_offaxis_bz` | deg | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 22) | swing angle of q_rel = conj(q0)*q w.r.t. the tag body z (off-axis rotation since ARM) |
| 126 | `theta_zk_abs` | `theta_zk_abs` | rad | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 23) | absolute ZK heading, gravity-up method M3 (abs_s*atan2(R32,R31) + abs_c), live |
| 127 | `theta_abs_arm` | `theta_abs_arm` | rad | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 24) | zk_abs: circular mean of theta_zk_abs over the last 1.0 s before ARM (live window before ARM, held after) |
| 128 | `abs_std` | `abs_std` | deg | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 25) | zk_abs: std of theta_zk_abs in that window |
| 129 | `abs_ok` | `abs_ok` | 0/1 | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 26) | zk_abs: window full (100 valid samples) and ZK speed <= 0.02 m/s |
| 130 | `xs_delta` | `xs_delta` | deg | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 27) | Xsens psi0 heading change since ARM (reference only) |
| 131 | `xs_grav_arm` | `xs_grav_arm` | rad | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 28) | Xsens accelerometer heading theta_acc, mean over the same 1 s window (held after ARM, reference only) |
| 132 | `abs_minus_xs` | `abs_minus_xs` | deg | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 29) | theta_abs_arm - xs_grav_arm (ZK absolute vs Xsens gravity heading at ARM) |
| 133 | `zk_ori_age` | `zk_ori_age` | s | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 30) | age of the last new /zerokey/orientation message (99 = never) |
| 134 | `zk_off_warn` | `zk_off_warn` | 0/1 | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 31) | zk_offaxis_bz > 30 deg (warning only) |
| 135 | `theta_init` | `theta_init` | rad | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 32) | theta_init of the ZK heading (facing_up 0, zk_abs theta_abs_arm, xsens_at_arm Xsens at ARM) |
| 136 | `v3_ids` | `control_sensors_id` `zk_heading_method_id` `zk_heading_init_id` `pf_pred_hold_id` `turn_tuning_id` | - | ZK_Input_PF_bus | ZK_Input_PF/heading_src (out 33) | selectors: control_sensors 0 zk_xsens 1 zk_only; method 0 world_axis 1 body_z; init 0 xsens_at_arm 1 facing_up 2 zk_abs; pf_pred_hold 0/1; turn_tuning 0 v2 1 v3 |
| 137 | `pf_hold` | `pf_hold` | 0/1 | ZK_Input_PF_bus | ZK_Input_PF/pf_vel_src (out 2) | PF prediction held (pf_pred_hold and /v_cmd/ < 0.01 m/s): correction only |
| 138 | `ig_imu_warn` | `ig_imu_warn` | 0/1 | Guards_bus | Guards/input_guard (out 10) | input_guard: IMU missing / older than 0.5 s while not required (zk_only, warning only) |
| 139 | `ig_ori_stale` | `ig_ori_stale` | 0/1 | Guards_bus | Guards/input_guard (out 11) | input_guard: no new ZK orientation for stale_T after READY (zk_only) -> PWM neutral, reason 14 |
| 140 | `zk_att_new` | `zk_att_new` | 0/1 | ROS_IO_bus (via sel_sys_xy) | ROS_IO/sub_zk_orientation (IsNew) | IsNew of /zerokey/orientation |
| 141 | `psi_d` | `psi_d` | rad | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 6) | Line: desired heading theta_d of the guidance law (incl. crab_ff_deg), wrapped |
| 142 | `sig_ei` | `sig_ei` | m | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 7) | Line: ILOS integral term sigma*e_int (0 for v2/los) |
| 143 | `s_rem` | `s_rem` | m | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 8) | Line: remaining along-track distance to WP2 |
| 144 | `d_sw` | `d_sw` | m | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 9) | Line: switch distance (wp_switch predicted: max(WP_SW_MIN, u*T_STOP); 0.03 otherwise) |
| 145 | `tc_cut` | `tc_cut` | 0/1 | Turn_Control_bus | Turn_Control/turn_ctrl (out 6) | turn_ctrl: cut condition active |
| 146 | `tc_cut_thr` | `tc_cut_thr` | deg | Turn_Control_bus | Turn_Control/turn_ctrl (out 7) | turn_ctrl: cut threshold = rate*t_lead (+offset) used in this step |
| 147 | `tc_pulse_lvl` | `tc_pulse_lvl` | us | Turn_Control_bus | Turn_Control/turn_ctrl (out 8) | turn_ctrl: current pulse / small-turn level |
| 148 | `tc_kick_t` | `tc_kick_t` | s | Turn_Control_bus | Turn_Control/turn_ctrl (out 9) | turn_ctrl: time in the KICK / small-turn start phase |
| 149 | `pid3_out` | `pid3_out` | - | Turn_Control_bus | Turn_Control/sc_pid3_out | PID3_heading output W before turn_w_guard |
| 150 | `turn_hold_v` | `turn_hold_v` | m/s | Turn_Control_bus | Turn_Control/Turning_Straight_Mode (out 2) | Turning_Straight_Mode v command before Saturation4 (turn_hold: position hold; 0 with turn_hold off) |
| 151 | `pace_r` | `pace_r` | - | Guards_bus | Guards/pacing_check (out 1) | pacing_check: model time / wall time over WIN s (-1 = check off) |
| 152 | `pace_warn` | `pace_warn` | 0/1 | Guards_bus | Guards/pacing_check (out 2) | pacing_check: r < R_WARN for T_HOLD (banner 19) |
| 153 | `pace_stop` | `pace_stop` | 0/1 | Guards_bus | Guards/pacing_check (out 3) | pacing_check: latched stop (pacing_check stop, r < R_STOP for T_HOLD) -> PWM neutral, reason 20 |
| 154 | `v4_ids` | `v4_model_ver` `turn_alloc_id` `turn_hold_id` `turn_kick_id` `wp_switch_id` `pacing_id` `crab_ff_deg` `turn_u_run_us` `turn_t_lead_s` | - | (Logging) | Logging constant v4_ids_const | selectors: model 4; alloc 0 v3 1 per_track; hold 0 off 1 wp 2 start; kick 0 v3 1 v4; wp_switch 0 v3 1 predicted; pacing 0 off 1 warn 2 stop; crab_ff [deg]; u_run [us]; t_lead [s] |
| 155 | `trj_xr` | `traj_x_r` | m | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 10) | traj: rabbit position p1 = WP1 + d_traj*cos(th_final) |
| 156 | `trj_yr` | `traj_y_r` | m | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 11) | traj: rabbit position p2 = WP1 + d_traj*sin(th_final) |
| 157 | `trj_ex` | `traj_ex` | m | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 12) | traj: rabbit error along the body axis (+ = rabbit ahead), before the ex_max saturation |
| 158 | `trj_ey` | `traj_ey` | m | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 13) | traj: rabbit error lateral in the body frame, SIGNED (+ = rabbit on the robot left) |
| 159 | `trj_eth` | `traj_eth` | rad | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 14) | traj: th_r - theta wrapped (th_r = th_final + crab_ff) |
| 160 | `trj_v` | `traj_v_cmd` | m/s | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 15) | traj: law v_cmd = vr_ff*cos(eth) + Kx*sat(ex) before Saturation6 [0, v_max_run] |
| 161 | `trj_w` | `traj_omega_cmd` | rad/s | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 16) | traj: law omega_cmd = Ky*ey + Kth*sin(eth) before Saturation7 (+-45 deg/s) |
| 162 | `trj_lead` | `traj_lead` | m | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 17) | traj: rabbit lead = d_traj - robot along-track position from WP1 |
| 163 | `lg_id` | `guidance_id` | - | Line_Tracking_bus | Line_Tracking/Line_Tracking_Mode (out 18) | Line guidance law: 0 v2, 1 los, 2 ilos, 3 traj |
| 164 | `turn_dir_id` | `turn_dir_id` | - | Turn_Control_bus | Turn_Control/Turning_Straight_Mode (out 5) | B1 turn direction: +1/-1 CCW/CW (shortest), +2/-2 CCW/CW forced by turn_dir180 (Turning only) |
| 165 | `hold2_v1` | `hold2_v_p1` | m/s | Turn_Control_bus | Turn_Control/Turning_Straight_Mode (out 6) | B3 wp2axis hold velocity demand on p1 (0 unless turn_hold wp2axis) |
| 166 | `hold2_v2` | `hold2_v_p2` | m/s | Turn_Control_bus | Turn_Control/Turning_Straight_Mode (out 7) | B3 wp2axis hold velocity demand on p2 (0 unless turn_hold wp2axis) |
| 167 | `turn_dist_wp` | `turn_dist_wp` | m | Turn_Control_bus | Turn_Control/Turning_Straight_Mode (out 8) | distance of the controller centre to the corner waypoint (WP1 of the turning segment), Turning only |
| 168 | `ttf_dL` | `ttf_dL` | us | Turn_Control_bus | Turn_Control/turn_track_fb (out 1) | B2 total offset added to the left track in calc_pwm_v2 (+ = forward) |
| 169 | `ttf_dR` | `ttf_dR` | us | Turn_Control_bus | Turn_Control/turn_track_fb (out 2) | B2 total offset added to the right track in calc_pwm_v2 (+ = forward) |
| 170 | `ttf_vL` | `est_v_L` | m/s | Turn_Control_bus | Turn_Control/turn_track_fb (out 3) | B2 left-track ground speed estimate u_c - omega*b/2 (+ = forward) |
| 171 | `ttf_vR` | `est_v_R` | m/s | Turn_Control_bus | Turn_Control/turn_track_fb (out 4) | B2 right-track ground speed estimate u_c + omega*b/2 (+ = forward) |
| 172 | `ttf_uc` | `u_centre` | m/s | Turn_Control_bus | Turn_Control/turn_track_fb (out 5) | B2 centre forward speed estimate (LS fit of p_ctl or ZK velocity, low-pass) |
| 173 | `ttf_stk_L` | `stuck_L` | 0/1 | Turn_Control_bus | Turn_Control/turn_track_fb (out 6) | B2 left track stuck (turn RUN, commanded, not moving for T_STUCK) |
| 174 | `ttf_stk_R` | `stuck_R` | 0/1 | Turn_Control_bus | Turn_Control/turn_track_fb (out 7) | B2 right track stuck |
| 175 | `ttf_bst_L` | `stuck_step_L` | us | Turn_Control_bus | Turn_Control/turn_track_fb (out 8) | B2 stuck-step offset left track (turn_track_fb on) |
| 176 | `ttf_bst_R` | `stuck_step_R` | us | Turn_Control_bus | Turn_Control/turn_track_fb (out 9) | B2 stuck-step offset right track (turn_track_fb on) |
| 177 | `ttf_Tcm` | `centre_fb_T` | us | Turn_Control_bus | Turn_Control/turn_track_fb (out 10) | B2 common-mode offset of the centre-speed feedback (turn_track_fb on) |
| 178 | `turn_timer` | `turn_timer` | s | Turn_Control_bus | Turn_Control/turn_track_fb (out 11) | B4 time in Turning with PWM active (reset outside Turning) |
| 179 | `turn_timeout` | `turn_timeout` | 0/1 | Turn_Control_bus | Turn_Control/turn_track_fb (out 12) | B4 TURN TIMEOUT latched (turn_timer > turn_timeout_s) -> PWM neutral, reason 21 |
| 180 | `v6_ids` | `v6_model_ver` `turn_inv_id` `turn_db_set_id` `turn_dir180_id` `turn_track_fb_id` `turn_hold_id_v6` `traj_ky` `traj_vref` `turn_timeout_s` | - | (Logging) | Logging constant v6_ids_const | selectors: model 6; turn_inv 0 legacy 1 consistent; db set 1 v3_80_85_40_35 2 v5_60_45_60_55 3 wall_20261130; dir180 0 shortest 1 cw 2 ccw; track_fb 0/1; hold 0 off 1 wp 2 start 3 wp2axis; traj Ky [rad/s/m]; traj v_ref [m/s]; turn timeout [s] |
| 181 | `s_star` | `s_star_X` `s_star_Y` | mm | XY_PenCtrl_bus | XY_PenCtrl/xy_pen_ctrl (out 1) | XY stage target before clamp and rate limit (Line_Tracking: pen on the segment WP1->WP2 from p_hat, psi; other modes: stage centre) |
| 182 | `s_cmd` | `s_cmd_X` `s_cmd_Y` | mm | XY_PenCtrl_bus | XY_PenCtrl/xy_pen_ctrl (out 2) | XY stage command after clamp xy_lim and rate limit xy_rate (= /stage/target_pos x, y at 20 Hz when xy_enable 1) |
| 183 | `xy_clamped` | `xy_clamped` | 0/1 | XY_PenCtrl_bus | XY_PenCtrl/xy_pen_ctrl (out 3) | XY stage: s_star outside xy_lim on X or Y (command clamped) |
| 184 | `stage_pos_x` | `stage_pos_X` | mm | ROS_IO_bus | ROS_IO/SS_stage_pos_x | /stage/pos point.x (last received; 0 before the first message). Log only |
| 185 | `stage_pos_y` | `stage_pos_Y` | mm | ROS_IO_bus | ROS_IO/SS_stage_pos_y | /stage/pos point.y (last received; 0 before the first message). Log only |
| 186 | `stage_pos_new` | `stage_pos_new` | 0/1 | ROS_IO_bus | ROS_IO/dtc_stage_pos_new | /stage/pos new message in this step (Subscribe IsNew) |
| 187 | `stage_pos_age` | `stage_pos_age` | s | XY_PenCtrl_bus | XY_PenCtrl/xy_pen_ctrl (out 4) | model time since the last /stage/pos message (-1 = none received yet) |
| 188 | `xy_enable` | `xy_enable` | 0/1 | XY_PenCtrl_bus | XY_PenCtrl/xy_enable_const | setup_run xy_enable: 1 = /stage/target_pos published |

## Local Goto/From tags

| Subsystem | Tags |
|---|---|
| (root) | `SYS_BUS_1` |
| Mission_Chart | `Goto_Start_Position_Mode`, `K_yaw`, `WP1`, `WP2`, `dist`, `p1_ctl`, `p2_ctl`, `total_wps`, `wp_idx`, `yaw` |
| Turn_Control | `Turning_Straight_Mode`, `p1_ctl`, `p1_dot`, `p2_ctl`, `p2_dot`, `rate_ctrl`, `rate_new`, `rate_zk`, `turn_hold_v`, `yaw`, `zk_acc_new` |
| ZK_Input_PF | `PF_use_pos_filter_1`, `acc_x`, `acc_y`, `ang_vel_z`, `p1`, `p1_dot`, `p2`, `p2_dot`, `p_hat`, `p_raw`, `pf_hold`, `pf_v`, `psi_xs`, `quat_w`, `quat_x`, `quat_y`, `quat_z`, `u`, `v`, `v_cmd_delay_1`, `v_raw_mux_1`, `yaw`, `zg_vx`, `zg_vy`, `zg_vz`, `zg_x`, `zg_y`, `zg_z`, `zk_acc_new`, `zk_acc_rate`, `zk_att_valid`, `zk_dpsi`, `zk_fault_code`, `zk_gate_age`, `zk_gstate`, `zk_ins`, `zk_new_rate`, `zk_pf`, `zk_raw_ins`, `zk_reacq_count`, `zk_reacq_jump`, `zk_rej_count`, `zk_rej_flags`, `zk_seq`, `zk_stamp`, `zk_stamp_nsec`, `zk_stamp_sec` |

## Port units of the mode subsystems

Inport / Outport names of Goto_Start_Position_Mode, Stop_Destination_Mode, Line_Tracking_Mode and Turning_Straight_Mode carry
the unit, e.g. `x = p1 [m]`, `theta [rad]`, `v_cmd [m/s]`. `omega_cmd = k_w*omega [m/s]`: the mode output after the Gain
k_w = 0.1443 m (half track gauge), i.e. the track-speed difference W, not omega. Ports marked `(unused)` / `(= 0)` are kept for the wiring.
