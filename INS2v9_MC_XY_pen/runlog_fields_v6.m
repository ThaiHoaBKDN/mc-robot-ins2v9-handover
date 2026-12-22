function F = runlog_fields_v6()
%RUNLOG_FIELDS_V2  Copy of runlog_fields_ins2.m for the INS2v2 model (2026-11-27, content unchanged).
%RUNLOG_FIELDS_INS2  (copy of runlog_fields_ins0.m + INS2 channels at the end, 2026-11-27) Channel definitions of the run log - single source of truth.
%
%   Both the model's RUN_LOGGER subsystem and the CSV column names of save_run_log.m are generated from this file.
%   To reorder or add channels, edit only this file and rerun build_runlogger.m.
%
%   Each entry: {GotoTag, width, {column names}, unit, description}
%   build_runlogger.m rejects an entry whose width differs from the number of column names.

F = {
% Raw inputs: ZeroKey RTLS
  'x'         1  {'zk_x'}                       'm'      'ZeroKey world x (horizontal, + = left)'
  'y'         1  {'zk_y'}                       'm'      'ZeroKey world y (+ = out of the wall)'
  'z'         1  {'zk_z'}                       'm'      'ZeroKey world z (+ = ceiling)'
  'x_dot'     1  {'zk_vx'}                      'm/s'    'ZeroKey velocity x'
  'y_dot'     1  {'zk_vy'}                      'm/s'    'ZeroKey velocity y'
  'z_dot'     1  {'zk_vz'}                      'm/s'    'ZeroKey velocity z'
  'quat_w'    1  {'zk_qw'}                      '-'      'ZeroKey quaternion w'
  'quat_x'    1  {'zk_qx'}                      '-'      'ZeroKey quaternion x'
  'quat_y'    1  {'zk_qy'}                      '-'      'ZeroKey quaternion y'
  'quat_z'    1  {'zk_qz'}                      '-'      'ZeroKey quaternion z'

% Raw inputs: Xsens IMU
  'qw'        1  {'imu_qw'}                     '-'      'IMU quaternion w (source of the heading)'
  'qx'        1  {'imu_qx'}                     '-'      'IMU quaternion x'
  'qy'        1  {'imu_qy'}                     '-'      'IMU quaternion y'
  'qz'        1  {'imu_qz'}                     '-'      'IMU quaternion z'
  'acc_x'     1  {'imu_ax'}                     'm/s^2'  'IMU acceleration x (to check the gravity direction)'
  'acc_y'     1  {'imu_ay'}                     'm/s^2'  'IMU acceleration y'
  'acc_z'     1  {'imu_az'}                     'm/s^2'  'IMU acceleration z'
  'ang_vel_x' 1  {'imu_gx'}                     'rad/s'  'IMU angular rate x'
  'ang_vel_y' 1  {'imu_gy'}                     'rad/s'  'IMU angular rate y'
  'ang_vel_z' 1  {'imu_gz'}                     'rad/s'  'IMU angular rate z (about the top-plate normal); w feedback only with zk_xsens (INS2v3: w_meas)'

% Plane states (plane_project / transform_state outputs)
  'p1'        1  {'p1'}                         'm'      'plane axis 1 = height (= zk_z)'
  'p2'        1  {'p2'}                         'm'      'plane axis 2 = horizontal (= zk_x)'
  'p1_dot'    1  {'p1_dot'}                     'm/s'    'plane axis 1 velocity'
  'p2_dot'    1  {'p2_dot'}                     'm/s'    'plane axis 2 velocity'
  'n_off'     1  {'n_off'}                      'm'      'wall-normal offset (= zk_y). Should be constant'
  'yaw'       1  {'psi'}                        'rad'    'in-plane heading. Angle from the p1 axis toward the p2 axis'
  'u'         1  {'u_body'}                     'm/s'    'body forward speed (v feedback of Sum3)'
  'v'         1  {'v_body'}                     'm/s'    'body lateral speed (slip indicator)'

% Mission state
  'mode'      4  {'mode_goto_start','mode_turning','mode_line','mode_stop'} ...
                                                '0/1'    'the 4 Stateflow mode flags'
  'wp_idx'    1  {'wp_idx'}                     '-'      'current waypoint index'
  'total_wps' 1  {'total_wps'}                  '-'      'total number of waypoints'
  'WP1'       2  {'wp1_p1','wp1_p2'}            'm'      'start point of the current segment (plane coordinates)'
  'WP2'       2  {'wp2_p1','wp2_p2'}            'm'      'target point of the current segment (plane coordinates)'
  % The four columns below are enabled-subsystem outputs: 1 before the mode is first active, last value held while inactive.
  % Use them only where the matching mode_* == 1.
  'dist'      1  {'dist_to_wp1'}                'm'      'remaining distance. Valid only while mode_goto_start==1. 1 before'
  % dist_to_WP2 = (WP2-p) projected on the path direction. Signed (negative after passing the waypoint plane).
  'dist_2'    1  {'dist_to_wp2'}                'm'      'along-track distance left (signed). Valid only while mode_line==1. 1 before'
  'th_err_2'  1  {'th_err_turning'}             'rad'    'angle error. Valid only while mode_turning==1. 1 before'
  'cross_track_err' 1 {'cross_track_err'}       'm'      'cross-track error, the quantity of the 1 mm goal. Valid only while mode_line==1 (held otherwise)'

% Commands and actual outputs
  'V_command'      1 {'v_cmd'}                  'm/s'    'forward speed command'
  'V_output'       1 {'v_act'}                  'm/s'    'forward speed measured (= u_body)'
  % w_cmd = 0.1443 x omega_cmd,  w_act = 0.1443 x imu_gz  (same scale, directly comparable)
  % Angular rate: omega = w_cmd / 0.1443 [rad/s].  Saturation |w_cmd| = 0.1443 x 0.785 = 0.1133 (45 deg/s)
  % Whether 0.1443 is half the track width [m] or a tuning gain has not been confirmed.
  'omega_command'  1 {'w_cmd'}         '0.1443*rad/s'  'steering command. omega[rad/s] = w_cmd/0.1443'
  'w_output'       1 {'w_act'}         '0.1443*rad/s'  'steering measured = 0.1443 x imu_gz. Same scale as w_cmd, directly comparable'
  'vr_feedforward' 1 {'vr_ff'}                  'm/s'    'forward speed feed-forward'
  'left'           1 {'pwm_left'}               'us'     'left motor PWM (1100~1900)'
  'right'          1 {'pwm_right'}              'us'     'right motor PWM (1100~1900)'

% ZeroKey derived (at the end)
  % The inner steering loop feedback (Multiply7) is this value: w_act = 0.1443 x psi_dot.  imu_gz is for comparison (same sign convention).
  'psi_dot'        1 {'psi_dot'}                'rad/s'  'in-plane yaw rate. ZeroKey heading difference + 2 Hz LPF (MATLAB Function14). For comparison with imu_gz'

% ZeroKey position filter (PF_filter, zk_pos_filter_step_v6.m). Models without these channels get no columns.
  % Note: dist_to_wp1, dist_to_wp2, cross_track_err are computed from the position seen by the controller (p_hat if use_pos_filter=1).
  % For A/B comparisons use ct_raw and ct_hat.
  'p_hat'      2 {'p1_hat','p2_hat'}            'm'      'position estimate (plane coordinates). Raw position before initialisation'
  'p_raw'      2 {'p1_raw','p2_raw'}            'm'      'raw ZeroKey position (plane coordinates, = p1, p2)'
  'pf_innov'   1 {'pf_innov'}                   'm'      '|z - p_hat| of the last new sample'
  'pf_reject'  1 {'pf_reject'}                  '0/1'    '1 if the latest position sample was rejected by the gate'
  'pf_v_stale' 1 {'pf_v_stale'}                 '0/1'    '1 if the velocity has not changed for >= 0.3 s and the substitute (last speed x IMU heading) is active'
  'ct_raw'     1 {'ct_raw'}                     'm'      'cross-track error from the raw position (signed, + = left of the path). Valid only while mode_line==1'
  'ct_hat'     1 {'ct_hat'}                     'm'      'cross-track error from p_hat (signed, + = left of the path). Valid only while mode_line==1'

% INS2 model (Tracked_UGV_ZeroKey_XsensIMU_INS2_261118) only, 2026-11-18
  'vel_ok'      1 {'vel_ok'}                    '0/1'    'zk_vel_watchdog: 1 = ZeroKey velocity usable. 0 = speed_controller uses feed-forward only (KP, KI off)'
  'ig_ready'    1 {'ig_ready'}                  '0/1'    'input_guard: IMU and ZeroKey position both fresh for >= 1 s (latched). Chart leaves Wait_Ready when 1'
  'ig_imu_age'  1 {'ig_imu_age'}                's'      'input_guard: time since the last /imu/data message with |q| >= 0.5 (99 = never)'
  'ig_zk_age'   1 {'ig_zk_age'}                 's'      'input_guard: time since the last non-zero /zerokey/position message (99 = never)'
  'ig_vel_age'  1 {'ig_vel_age'}                's'      'input_guard: time since the last /zerokey/vel message (99 = never). Logged only'
  'ig_fault'    1 {'ig_fault'}                  '0/1'    'input_guard: IMU age > 0.5 s after ready. LATCHED until the model is restarted'
  'ig_zk_stale' 1 {'ig_zk_stale'}               '0/1'    'input_guard: ZeroKey age > 1.0 s after ready. Clears after 0.5 s of fresh data (age <= 0.5 s)'
  'pwm_hold'    1 {'pwm_hold'}                  '0/1'    'input_guard: 1 = /motor_pwm forced to 1500/1500 (not ready, fault, zk_stale or not armed)'
  'pwm_sent'    2 {'pwm_sent_left','pwm_sent_right'} 'us' 'PWM at the Rate Transition input (= sent to /motor_pwm at 20 Hz), after pwm_hold'
  % v0.1 (2026-11-18)
  'armed'       1 {'armed'}                     '0/1'    'dashboard ARM switch (ARM_const = arm_cmd; v0.2: 1 at every Run, click = DISARM). 0 = PWM neutral and speed integrator reset; the Chart leaves Wait_Ready only when 1 (disarming later does not reset the Chart)'

% INS2 model (Tracked_UGV_ZeroKey_XsensIMU_INS2_261127) only, 2026-11-27. x y z x_dot y_dot z_dot above stay RAW;
% p1 p2 p1_dot p2_dot n_off are computed from the ACCEPTED sample (zg_*).
  'zg_x'        1 {'zg_x'}                      'm'      'zk_gate_ins2: accepted ZK position x (held between accepted samples; + tau_pred*v if use_pred)'
  'zg_y'        1 {'zg_y'}                      'm'      'zk_gate_ins2: accepted ZK position y (wall normal, side band)'
  'zg_z'        1 {'zg_z'}                      'm'      'zk_gate_ins2: accepted ZK position z'
  'zg_vx'       1 {'zg_vx'}                     'm/s'    'zk_gate_ins2: ZK velocity x of the last accepted sample'
  'zg_vy'       1 {'zg_vy'}                     'm/s'    'zk_gate_ins2: ZK velocity y of the last accepted sample'
  'zg_vz'       1 {'zg_vz'}                     'm/s'    'zk_gate_ins2: ZK velocity z of the last accepted sample'
  'zk_acc_new'  1 {'zk_acc_new'}                '0/1'    'zk_gate_ins2: 1 at the step a new sample (new header stamp) was accepted'
  'zk_gstate'   1 {'zk_gstate'}                 '-'      'zk_gate_ins2 state: 0 no data, 1 acquire, 2 track, 3 stale, 4 fault'
  'zk_fault_code' 1 {'zk_fault_code'}           '-'      'zk_gate_ins2: 0 none, 1 side band (side_fault_n samples), 2 re-acquisition jump > reacq_fault. Latched'
  'zk_rej_flags' 1 {'zk_rej_flags'}             '-'      'zk_gate_ins2 reject flags of this step: 1 position gate, 2 implied speed, 4 side band, 8 not plausible (re-acquisition)'
  'zk_rej_count' 1 {'zk_rej_count'}             '-'      'zk_gate_ins2: rejected samples since Run'
  'zk_reacq_count' 1 {'zk_reacq_count'}         '-'      'zk_gate_ins2: re-acquisitions since Run'
  'zk_reacq_jump' 1 {'zk_reacq_jump'}           'm'      'zk_gate_ins2: |p - p_last_valid| of the last re-acquisition'
  'zk_acc_rate' 1 {'zk_acc_rate'}               '1/s'    'zk_gate_ins2: accepted samples in the last 1 s'
  'zk_new_rate' 1 {'zk_new_rate'}               '1/s'    'zk_gate_ins2: new samples (new header stamp) in the last 1 s'
  'zk_gate_age' 1 {'zk_gate_age'}               's'      'zk_gate_ins2: time since the last accepted sample (99 = never)'
  'zk_stamp'    1 {'zk_stamp'}                  's'      'header stamp of the last new /zerokey/position message (NUC ROS time)'
  'zk_seq'      1 {'zk_seq'}                    '-'      'latest /zerokey/seq (un-stamped, NOT associated with the position sample)'
  'zk_ins'      1 {'zk_ins'}                    '-'      'latest /zerokey/ins_seq (0/1, un-stamped, not associated)'
  'zk_pf'       1 {'zk_pf'}                     '-'      'latest 10*ins_state + us_state (43 = normal; un-stamped, not associated)'
  'zk_dpsi'     1 {'zk_dpsi'}                   'deg'    'zk_att_ins2: ZK rotation about the reference world axis since ARM (att_sign applied)'
  'zk_dtheta_xs' 1 {'zk_dtheta_xs'}             'deg'    'zk_att_ins2: Xsens heading change since ARM'
  'zk_ddiff'    1 {'zk_ddiff'}                  'deg'    'zk_att_ins2: zk_dpsi - zk_dtheta_xs (wrapped)'
  'zk_offaxis'  1 {'zk_offaxis'}                'deg'    'zk_att_ins2: swing (off-axis) part of the ZK rotation since ARM'
  'zk_att_warn' 1 {'zk_att_warn'}               '0/1'    'zk_att_ins2: |ddiff| > warn_dpsi_deg or offaxis > warn_off_deg (warning only, no fault)'
  'zk_axis_id'  1 {'zk_axis_id'}                '-'      'zk_att_ins2: world axis closest to the tag body z at ARM: +-1 x, +-2 y, +-3 z (0 = none yet)'
  'zk_att_valid' 1 {'zk_att_valid'}             '0/1'    'zk_att_ins2: 1 when a reference is held and the quaternion is valid'
  'ig_reason'   1 {'ig_reason'}                 '-'      'input_guard_ins2: 0 OK, 1 FAULT IMU, 2 FAULT ZK side, 3 FAULT ZK jump, 4 WP NOT TAUGHT, 5 ZK STALE, 6 ZK RE-ACQUIRING, 7 NOT READY IMU, 8 NOT READY ZK, 9 DISARMED, 10 MISSION DONE, 12 FAULT heading, 14 ZK ORIENTATION STALE (v3), 15 NOT READY ZK orientation (v3), 20 PACING STOP (v4), 21 TURN TIMEOUT (v6)'
  'ig_imu_rate' 1 {'ig_imu_rate'}               '1/s'    'input_guard_ins2: new /imu/data messages in the last 1 s'
  'wp_taught'   1 {'wp_taught'}                 '0/1'    'waypoints_INS2_20261127.m WP_TAUGHT (0 = model refuses to arm)'
  % Task I (2026-11-27): turn controller v2 (block turn_ctrl), tag offset (block tag_offset)
  'tc_W'        1 {'tc_W'}                      '-'      'turn_ctrl output = W into calc_pwm_v2 (v1: = turn_w_guard output; v2 in Turning: from the v2 law)'
  'tc_phase'    1 {'tc_phase'}                  '-'      'turn_ctrl v2 phase: 0 off/pass-through, 1 KICK, 2 RUN, 3 PULSE, 4 HOLD, 5 ENTRY'
  'tc_u'        1 {'tc_u'}                      'us'     'turn_ctrl v2 turn-PWM differential, + = CCW (0 when v1 or not turning)'
  'tc_rate'     1 {'tc_rate'}                   'deg/s'  'turn_ctrl: rate used by v2 in deg/s = rate_ctrl (Xsens gz with heading xsens; ZK rate with zk / zk_only)'
  'tc_exit_ok'  1 {'tc_exit_ok'}                '0/1'    'turn_ctrl: Chart exit permission (v1: 1; v2: |gz| < r_stop)'
  'p1_tag'      1 {'p1_tag'}                    'm'      'controller position BEFORE the tag-offset correction (PF_Switch output, = ZK tag), p1'
  'p2_tag'      1 {'p2_tag'}                    'm'      'controller position BEFORE the tag-offset correction, p2'
  'p1_ctl'      1 {'p1_ctr'}                    'm'      'controller position = turning centre p_tag - R(psi)*tag_offset, p1 (= p1_tag when tag_offset = [0 0])'
  'p2_ctl'      1 {'p2_ctr'}                    'm'      'controller position = turning centre, p2'
  % Items 10-14 (2026-11-27 night): sources (heading_src, zk_vel_src, pf_vel_src, zk_mode_check). Always logged.
  'rate_ctrl'   1 {'rate_ctrl'}                 'rad/s'  'yaw rate used by turn_ctrl (xsens: imu gz; zk: rate_zk)'
  'rate_new'    1 {'rate_new'}                  '0/1'    'new-sample flag of rate_ctrl (xsens: IMU IsNew; zk: new ZK stamp)'
  'theta_xs_psi0' 1 {'theta_xs_psi0'}           'rad'    'Xsens heading, psi0 version (quaternion yaw since Run + psi0; robot assumed facing up)'
  'theta_xs_grav' 1 {'theta_xs_grav'}           'rad'    'Xsens heading, gravity version (complementary filter acc + gyro, heading_hold.py law, fwd_axis -90 deg)'
  'theta_acc'   1 {'theta_acc'}                 'rad'    'accelerometer heading fwd_axis - atan2(ay_f, ax_f) (low-pass 0.3 s)'
  'gz_bias'     1 {'gz_bias'}                   'rad/s'  'gyro z bias of the still start (frozen at the first rotation)'
  'theta_zk'    1 {'theta_zk'}                  'rad'    'ZK heading = theta_init + dpsi_zk (jump-filtered), valid when zk_hdg_ok = 1'
  'rate_zk'     1 {'rate_zk'}                   'rad/s'  'ZK heading rate: low-passed derivative of unwrapped theta_zk over ZK header stamps'
  'zk_hdg_ok'   1 {'zk_hdg_ok'}                 '0/1'    'theta_zk valid (ZK attitude reference held since ARM)'
  'hdg_act'     1 {'hdg_act'}                   '-'      'active heading source: 0 Xsens (psi0 or gravity per theta_ref_mode), 1 ZK'
  'hdg_diff'    1 {'hdg_diff'}                  'deg'    'heading watchdog: controller heading minus the other heading (0 when ZK heading invalid)'
  'hdg_warn'    1 {'hdg_warn'}                  '0/1'    'heading watchdog: |hdg_diff| > 10 deg'
  'hdg_fault'   1 {'hdg_fault'}                 '0/1'    'heading watchdog FAULT (preset full only, latched) -> input_guard reason 12'
  'zk_hdg_rej'  1 {'zk_hdg_rej'}                '-'      'ZK heading samples held by the jump filter (> 5 deg, not yet confirmed by 2 samples), count'
  'sel_ids'     4 {'zk_mode', 'heading_src_id', 'theta_ref_id', 'pf_pred_id'} '-' 'selectors: zk_mode 2/0; heading_src 0 xsens 1 zk; theta_ref 0 psi0_start 1 gravity; pf_pred 0 zk_vel 1 cmd_along_heading'
  'vdp_x'       1 {'vdp_x'}                     'm/s'    'filtered ZK dpos/dt, world x (zk_vel_src; the zk_gate velocity when zk_mode = 0)'
  'vdp_y'       1 {'vdp_y'}                     'm/s'    'filtered ZK dpos/dt, world y'
  'vdp_z'       1 {'vdp_z'}                     'm/s'    'filtered ZK dpos/dt, world z'
  'pf_v'        2 {'pf_v1', 'pf_v2'}            'm/s'    'velocity used by the PF prediction [p1 p2] (zk_vel or cmd_along_heading)'
  'zk_mode_ok'  1 {'zk_mode_ok'}                '0/1'    'zk_mode_check: ZK data confirmed to match zk_mode'
  'zk_mode_n_ins1' 1 {'zk_mode_n_ins1'}         '-'      'zk_mode_check: new ZK samples with ins:1 (count)'
  % INS2v3 (2026-11-28): ZeroKey-only option, body-z ZK heading, zk_abs, Xsens reference comparison. Always logged.
  'w_meas'      1 {'w_meas'}                    'rad/s'  'yaw rate into the speed loop / PID3 (w_act before lpf_w): zk_xsens = imu gz, zk_only = rate_zk'
  'theta_zk_bodyz' 1 {'theta_zk_bodyz'}         'rad'    'theta_init + body-z twist of conj(q0)*q since ARM, unwrapped, no jump filter (0 before ARM)'
  'theta_zk_world' 1 {'theta_zk_world'}         'rad'    'theta_init + world-axis twist dpsi_zk (INS2v2 method), wrapped, no jump filter (0 before ARM)'
  'zk_offaxis_bz' 1 {'zk_offaxis_bz'}           'deg'    'swing angle of q_rel = conj(q0)*q w.r.t. the tag body z (off-axis rotation since ARM)'
  'theta_zk_abs' 1 {'theta_zk_abs'}             'rad'    'absolute ZK heading, gravity-up method M3 (abs_s*atan2(R32,R31) + abs_c), live'
  'theta_abs_arm' 1 {'theta_abs_arm'}           'rad'    'zk_abs: circular mean of theta_zk_abs over the last 1.0 s before ARM (live window before ARM, held after)'
  'abs_std'     1 {'abs_std'}                   'deg'    'zk_abs: std of theta_zk_abs in that window'
  'abs_ok'      1 {'abs_ok'}                    '0/1'    'zk_abs: window full (100 valid samples) and ZK speed <= 0.02 m/s'
  'xs_delta'    1 {'xs_delta'}                  'deg'    'Xsens psi0 heading change since ARM (reference only)'
  'xs_grav_arm' 1 {'xs_grav_arm'}               'rad'    'Xsens accelerometer heading theta_acc, mean over the same 1 s window (held after ARM, reference only)'
  'abs_minus_xs' 1 {'abs_minus_xs'}             'deg'    'theta_abs_arm - xs_grav_arm (ZK absolute vs Xsens gravity heading at ARM)'
  'zk_ori_age'  1 {'zk_ori_age'}                's'      'age of the last new /zerokey/orientation message (99 = never)'
  'zk_off_warn' 1 {'zk_off_warn'}               '0/1'    'zk_offaxis_bz > 30 deg (warning only)'
  'theta_init'  1 {'theta_init'}                'rad'    'theta_init of the ZK heading (facing_up 0, zk_abs theta_abs_arm, xsens_at_arm Xsens at ARM)'
  'v3_ids'      5 {'control_sensors_id', 'zk_heading_method_id', 'zk_heading_init_id', 'pf_pred_hold_id', 'turn_tuning_id'} '-' 'INS2v3 selectors: control_sensors 0 zk_xsens 1 zk_only; method 0 world_axis 1 body_z; init 0 xsens_at_arm 1 facing_up 2 zk_abs; pf_pred_hold 0/1; turn_tuning 0 v2 1 v3'
  'pf_hold'     1 {'pf_hold'}                   '0/1'    'PF prediction held (pf_pred_hold and |v_cmd| < 0.01 m/s): correction only'
  'ig_imu_warn' 1 {'ig_imu_warn'}               '0/1'    'input_guard: IMU missing / older than 0.5 s while not required (zk_only, warning only)'
  'ig_ori_stale' 1 {'ig_ori_stale'}             '0/1'    'input_guard: no new ZK orientation for stale_T after READY (zk_only) -> PWM neutral, reason 14'
  'zk_att_new'  1 {'zk_att_new'}                '0/1'    'IsNew of /zerokey/orientation'
  % INS2v4 (2026-11-30), log schema 5: v4 features. Always logged (values of the v3 path when a feature is off).
  'psi_d'       1 {'psi_d'}                     'rad'    'Line: desired heading theta_d of the guidance law (incl. crab_ff_deg), wrapped'
  'sig_ei'      1 {'sig_ei'}                    'm'      'Line: ILOS integral term sigma*e_int (0 for v2/los)'
  's_rem'       1 {'s_rem'}                     'm'      'Line: remaining along-track distance to WP2'
  'd_sw'        1 {'d_sw'}                      'm'      'Line: switch distance (wp_switch predicted: max(WP_SW_MIN, u*T_STOP); 0.03 otherwise)'
  'tc_cut'      1 {'tc_cut'}                    '0/1'    'turn_ctrl: cut condition active (v4 output)'
  'tc_cut_thr'  1 {'tc_cut_thr'}                'deg'    'turn_ctrl: cut threshold = rate*t_lead (+offset) used in this step'
  'tc_pulse_lvl' 1 {'tc_pulse_lvl'}             'us'     'turn_ctrl: current pulse / small-turn level'
  'tc_kick_t'   1 {'tc_kick_t'}                 's'      'turn_ctrl: time in the KICK / small-turn start phase'
  'pid3_out'    1 {'pid3_out'}                  '-'      'PID3_heading output W before turn_w_guard (not logged before v4)'
  'turn_hold_v' 1 {'turn_hold_v'}               'm/s'    'Turning_Straight_Mode v command before Saturation4 (turn_hold: position hold; 0 with turn_hold off)'
  'pace_r'      1 {'pace_r'}                    '-'      'pacing_check: model time / wall time over WIN s (-1 = check off)'
  'pace_warn'   1 {'pace_warn'}                 '0/1'    'pacing_check: r < R_WARN for T_HOLD (banner 19)'
  'pace_stop'   1 {'pace_stop'}                 '0/1'    'pacing_check: latched stop (pacing_check stop, r < R_STOP for T_HOLD) -> PWM neutral, reason 20'
  'v4_ids'      9 {'v4_model_ver', 'turn_alloc_id', 'turn_hold_id', 'turn_kick_id', 'wp_switch_id', 'pacing_id', 'crab_ff_deg', 'turn_u_run_us', 'turn_t_lead_s'} '-' 'INS2v4 selectors: model 4; alloc 0 v3 1 per_track; hold 0 off 1 wp 2 start; kick 0 v3 1 v4; wp_switch 0 v3 1 predicted; pacing 0 off 1 warn 2 stop; crab_ff [deg]; u_run [us]; t_lead [s]'
  % INS2v5 (2026-11-30), log schema 6: Line guidance 'traj' (Line_Tracking_ModeTBH outputs 10-18). 0 unless guidance_id = 3.
  % Line-subsystem outputs: valid only while mode_line == 1 (held otherwise). Reported cross-track stays ct_hat (path);
  % traj_ey is relative to the rabbit, not to the path.
  'trj_xr'      1 {'traj_x_r'}                  'm'      'traj: rabbit position p1 = WP1 + d_traj*cos(th_final)'
  'trj_yr'      1 {'traj_y_r'}                  'm'      'traj: rabbit position p2 = WP1 + d_traj*sin(th_final)'
  'trj_ex'      1 {'traj_ex'}                   'm'      'traj: rabbit error along the body axis (+ = rabbit ahead), before the ex_max saturation'
  'trj_ey'      1 {'traj_ey'}                   'm'      'traj: rabbit error lateral in the body frame, SIGNED (+ = rabbit on the robot left)'
  'trj_eth'     1 {'traj_eth'}                  'rad'    'traj: th_r - theta wrapped (th_r = th_final + crab_ff)'
  'trj_v'       1 {'traj_v_cmd'}                'm/s'    'traj: law v_cmd = vr_ff*cos(eth) + Kx*sat(ex) before Saturation6 [0, v_max_run]'
  'trj_w'       1 {'traj_omega_cmd'}            'rad/s'  'traj: law omega_cmd = Ky*ey + Kth*sin(eth) before Saturation7 (+-45 deg/s)'
  'trj_lead'    1 {'traj_lead'}                 'm'      'traj: rabbit lead = d_traj - robot along-track position from WP1'
  'lg_id'       1 {'guidance_id'}               '-'      'Line guidance law: 0 v2, 1 los, 2 ilos, 3 traj (INS2v5)'
  % INS2v6 (2026-11-30), log schema 7: turn options B1-B4 (Turn_Control: Turning_Straight_Mode outputs 4-7, turn_track_fb).
  % Turning_Straight_Mode outputs are held outside Turning. turn_track_fb estimates / stuck flags are computed also with
  % turn_track_fb 'off' (monitor); offsets, steps and T_cm are 0 when 'off'.
  'turn_dir_id'  1 {'turn_dir_id'}              '-'      'B1 turn direction: +1/-1 CCW/CW (shortest), +2/-2 CCW/CW forced by turn_dir180 (Turning only)'
  'hold2_v1'     1 {'hold2_v_p1'}               'm/s'    'B3 wp2axis hold velocity demand on p1 (0 unless turn_hold wp2axis)'
  'hold2_v2'     1 {'hold2_v_p2'}               'm/s'    'B3 wp2axis hold velocity demand on p2 (0 unless turn_hold wp2axis)'
  'turn_dist_wp' 1 {'turn_dist_wp'}             'm'      'distance of the controller centre to the corner waypoint (WP1 of the turning segment), Turning only'
  'ttf_vL'       1 {'est_v_L'}                  'm/s'    'B2 left-track ground speed estimate u_c - omega*b/2 (+ = forward)'
  'ttf_vR'       1 {'est_v_R'}                  'm/s'    'B2 right-track ground speed estimate u_c + omega*b/2 (+ = forward)'
  'ttf_uc'       1 {'u_centre'}                 'm/s'    'B2 centre forward speed estimate (LS fit of p_ctl or ZK velocity, low-pass)'
  'ttf_stk_L'    1 {'stuck_L'}                  '0/1'    'B2 left track stuck (turn RUN, commanded, not moving for T_STUCK)'
  'ttf_stk_R'    1 {'stuck_R'}                  '0/1'    'B2 right track stuck'
  'ttf_bst_L'    1 {'stuck_step_L'}             'us'     'B2 stuck-step offset left track (turn_track_fb on)'
  'ttf_bst_R'    1 {'stuck_step_R'}             'us'     'B2 stuck-step offset right track (turn_track_fb on)'
  'ttf_Tcm'      1 {'centre_fb_T'}              'us'     'B2 common-mode offset of the centre-speed feedback (turn_track_fb on)'
  'ttf_dL'       1 {'ttf_dL'}                   'us'     'B2 total offset added to the left track in calc_pwm_v2 (+ = forward)'
  'ttf_dR'       1 {'ttf_dR'}                   'us'     'B2 total offset added to the right track in calc_pwm_v2 (+ = forward)'
  'turn_timer'   1 {'turn_timer'}               's'      'B4 time in Turning with PWM active (reset outside Turning)'
  'turn_timeout' 1 {'turn_timeout'}             '0/1'    'B4 TURN TIMEOUT latched (turn_timer > turn_timeout_s) -> PWM neutral, reason 21'
  'v6_ids'       9 {'v6_model_ver', 'turn_inv_id', 'turn_db_set_id', 'turn_dir180_id', 'turn_track_fb_id', 'turn_hold_id_v6', 'traj_ky', 'traj_vref', 'turn_timeout_s'} '-' 'INS2v6 selectors: model 6; turn_inv 0 legacy 1 consistent; db set 1 v3_80_85_40_35 2 v5_60_45_60_55 3 wall_20261130; dir180 0 shortest 1 cw 2 ccw; track_fb 0/1; hold 0 off 1 wp 2 start 3 wp2axis; traj Ky [rad/s/m]; traj v_ref [m/s]; turn timeout [s]'
  % INS2v7_XY (2026-12-01), log schema 8: XY-stage pen compensation (XY_PenCtrl/xy_pen_ctrl) and /stage/pos (ROS_IO).
  % Stage axes: X = robot forward, Y = robot left, travel 0..50.8 mm. Not used by the robot control.
  's_star'        2 {'s_star_X', 's_star_Y'}    'mm'     'XY stage target before clamp and rate limit (Line_Tracking: pen on the segment WP1->WP2 from p_hat, psi; other modes: stage centre)'
  's_cmd'         2 {'s_cmd_X', 's_cmd_Y'}      'mm'     'XY stage command after clamp xy_lim and rate limit xy_rate (= /stage/target_pos x, y at 20 Hz when xy_enable 1)'
  'xy_clamped'    1 {'xy_clamped'}              '0/1'    'XY stage: s_star outside xy_lim on X or Y (command clamped)'
  'stage_pos_x'   1 {'stage_pos_X'}             'mm'     '/stage/pos point.x (last received; 0 before the first message). Log only'
  'stage_pos_y'   1 {'stage_pos_Y'}             'mm'     '/stage/pos point.y (last received; 0 before the first message). Log only'
  'stage_pos_new' 1 {'stage_pos_new'}           '0/1'    '/stage/pos new message in this step (Subscribe IsNew)'
  'stage_pos_age' 1 {'stage_pos_age'}           's'      'model time since the last /stage/pos message (-1 = none received yet)'
  'xy_enable'     1 {'xy_enable'}               '0/1'    'setup_run xy_enable: 1 = /stage/target_pos published'
};
end
