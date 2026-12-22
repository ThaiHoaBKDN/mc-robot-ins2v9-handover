function cfg = params_internal(U)
%PARAMS_INTERNAL  Internal parameters of Tracked_UGV_ZeroKey_INS2v9_20261207 (INS2v9, ZeroKey only).
%   INS2v9 (2026-12-07) = INS2v8 + xy.first_wp (XY stage idle on Line legs before that target WP). Rest unchanged.
%   INS2v8 (2026-12-04) = INS2v7_XY with every selector fixed to the value of the reference run 20261202_094904
%   (build report 00_admin\ins2v8_build_20261204\BUILD_REPORT.md). The numeric parameter struct cfg.model (base
%   variable 'ins2v2') is IDENTICAL to INS2v7_XY with the 094904 settings (checked: isequaln). Fields that only
%   served removed options are kept with their fixed value so the log columns (sel_ids, v3_ids, v4_ids, v6_ids)
%   and config.json keep the same meaning.
%   Fixed selectors (V8_FIXED below) are written into cfg.user and cfg.sources: config.json shows them as before.
%   A fixed selector given in U with ANOTHER value stops the Run (an old setup_run copy or a replay of a run that
%   INS2v8 cannot reproduce).
%   cfg = params_internal(U)   U = user settings from setup_run.m (already validated).
%
%   Called ONLY by setup_run.m. Do not call it from the model or from other scripts.
%   cfg.model   numeric struct -> base variable 'ins2v2', the ONLY parameter source of the model blocks
%   cfg.user    the user settings + the fixed selectors
%   cfg.*       readable copies for the log, plots and live figure
%   Units in the comments. Ts = 0.01 s everywhere (fixed-step solver).

cfg = struct();
cfg.model_name = 'Tracked_UGV_ZeroKey_INS2v9_20261207';
U = apply_fixed(U, v8_fixed());
cfg.zk_insmode = 2;            % expected gateway INSMODE; checked against the data at Run (zk_mode_check)
cfg.user = U;
cfg.sources = struct('zk_mode', 2, 'heading_src', 'zk', ...
    'zk_heading_init', 'zk_abs', 'theta_ref_mode', 'psi0_start', 'pf_pred', 'zk_vel', ...
    'control_sensors', 'zk_only', 'zk_heading_method', 'body_z', ...
    'pf_pred_hold', true, 'turn_tuning', 'v3', 'line_guidance', 'traj', ...
    'turn_alloc', 'v3', 'turn_u_run_us', double(U.turn_u_run_us), 'turn_t_lead_s', double(U.turn_t_lead_s), 'turn_hold', 'wp', ...
    'turn_kick', 'v3', 'crab_ff_deg', double(U.crab_ff_deg), 'wp_switch', 'fixed', ...
    'v_approach_cap', double(U.v_approach_cap), 'pacing_check', char(U.pacing_check), ...
    'turn_inv', 'consistent', 'turn_db_set', 'auto', 'turn_dir180', 'cw', ...
    'turn_track_fb', 'off', 'traj_ky_override', NaN, 'traj_vref_override', NaN);
cfg.model_version = 'v9';      % INS2v9 = INS2v8 (selectors fixed to run 20261202_094904) + xy.first_wp

m = struct();
% ---------------- user-level values ----------------
m.v_max_run      = U.v_max_run;          % [m/s] speed limit (Goto/Line/Turning/Stop saturations, rabbit speed)
m.use_pos_filter = U.use_pos_filter;     % 0 gated raw ZK, 1 PF_filter p_hat (setup_run section 3)
m.tag_offset     = double(U.tag_offset(:).');   % [fwd left] m
m.arm_cmd        = 1;                    % start ARMED (operation with RC CH5/CH6; ARM switch = DISARM backup)

% ---------------- safety preset ----------------
switch char(U.safety_preset)
    case 'test'   % runs 20261127_173447 / 174019 (operator supervised)
        S = struct('gate_stop', 0, 'stale_T', 3.0, 'reacq_hold', 0, 'side_band_fault', false, 'reacq_fault_max', 1.00);
    case 'full'
        S = struct('gate_stop', 1, 'stale_T', 0.5, 'reacq_hold', 1.0, 'side_band_fault', true, 'reacq_fault_max', 0.20);
end
cfg.safety = S;
cfg.test_mode_relaxed = double(strcmp(char(U.safety_preset), 'test'));

% ---------------- waypoints (2..20 rows, padded to 20 with the last row) ----------------
WP = double(U.WP);
n = size(WP, 1);
wp_pad = repmat(WP(n, :), 20, 1);
wp_pad(1:n, :) = WP;
m.wp_pad    = wp_pad;                    % [m] [p1 p2] = [z x]
m.n_wp      = n;
m.wp_taught = 1;                         % WP are typed in setup_run.m (validated) -> always "taught"

% ---------------- ZeroKey step gate (zk_gate_ins2) ----------------
G = struct('gate_pos', 0.03, ...         % [m]   max step between accepted samples (scaled by dt)
           'gate_v', 0.5, ...            % [m/s] max implied speed
           'stale_T', S.stale_T, ...     % [s]   no accepted sample this long -> STALE (neutral PWM)
           'side_min', 0.0, 'side_max', 0.4, ...   % [m] wall-side band (world y)
           'reacq_pos0', 0.05, 'reacq_vel', 0.3, ...
           'ok_T', 1.0, ...              % [s]   consistent samples needed after a re-acquisition
           'reacq_fault', S.reacq_fault_max, ...   % [m] re-acquired farther than this -> FAULT
           'tau_pred', 0.0, 'use_pred', 0, ...
           'side_fault_n', 3, ...        % samples outside the band -> FAULT (inf = warning only)
           'dt_min', 0.04, ...           % [s]
           'gate_stop', S.gate_stop, ... % 0 = step gate only logs, 1 = reject stops
           'reacq_hold', S.reacq_hold);  % [s] PWM hold after a re-acquisition
if ~S.side_band_fault
    G.side_fault_n = inf;
end
cfg.zk_gate = G;
m.zk_gate = G;
m.zk_gate_prm = [G.gate_pos G.gate_v G.stale_T G.side_min G.side_max G.reacq_pos0 G.reacq_vel ...
                 G.ok_T G.reacq_fault G.tau_pred G.use_pred G.side_fault_n G.dt_min G.gate_stop G.reacq_hold];

% ---------------- ZK vs Xsens attitude check (block ZK_att, warning only) ----------------
A = struct('warn_dpsi_deg', 5, 'warn_off_deg', 20, 'att_sign', 1);
cfg.zk_att = A;
m.zk_att_prm = [A.warn_dpsi_deg A.warn_off_deg A.att_sign];

% ---------------- position filter (PF_filter, zk_pos_filter_step_v6) ----------------
m.pf = struct('tau', 4.0, ...            % [s] correction time constant
              'gate', 0.15, ...          % [m] innovation gate
              't_reject_max', 2.0, ...   % [s] accept again after rejecting this long
              'reset_dist', 0.5, ...     % [m] re-initialise p_hat above this innovation
              'k_ct_scale', 0.6, ...     % [-] (not used by 'traj')
              't_v_stale', 0.3);         % [s] ZK velocity unchanged this long -> fallback (zk_pos_filter_step_v6)

% ---------------- tracking / mode gains ----------------
m.ctrl = struct('K_dist', 1.0, ...       % Goto_Start_Position distance gain
                'K_yaw', 0.3, ...        % Goto_Start / Turning heading gain
                'K_px', 0.8, ...         % 'traj' Kx [1/s]
                'K_py', 2, ...           % 'traj' Ky [rad/s/m]
                'K_ptheta', 3.0, ...     % 'traj' Kth [1/s]
                'mode_goto', 1, ...      % ControlMode input of Goto_Start_Position
                'mode_stop', 2, ...      % ControlMode input of Stop_Destination
                'omega_max_deg', 45, ... % [deg/s] omega_cmd limit of every mode
                'k_w', 0.1443, ...       % [-/(rad/s)] W = k_w * omega (track geometry)
                'psi0', 0, ...           % [rad] Xsens heading reference at the first IMU sample (reference only)
                'fc_w', 3, ...           % [Hz] low-pass on imu_gz (lpf_w)
                'stop_delay', 2.0);      % [s] Stop_Destination -> Stop Simulation delay

% ---------------- PID3 (heading PID of Goto / Line; Turning uses turn_ctrl) ----------------
m.pid3 = struct('P', 2, 'I', 0.5, 'D', 0, 'N', 100, 'lim', 0.5);

% ---------------- PWM allocation (calc_pwm_v2, 'v3') ----------------
%   ONE source for the per-track, per-direction deadband compensation [L_fwd L_rev R_fwd R_rev] us, used by
%   calc_pwm_v2 (DB_*) and by the turn_ctrl inverse (k_u, c_ccw, c_cw; TC below).
%   Set 'v5_60_45_60_55' = every run since 20261130_143858 (INS2v6 BUILD.md section A).
%   DB_* must equal DB_L_FWD ... DB_R_REV in the Arduino sketch if the sketch compensates too (open point).
DB = [60 45 60 55];
cfg.db_set = 'v5_60_45_60_55';
cfg.db_sets = struct('v5_60_45_60_55', DB);
m.pwm = struct('throttle_sign', 1, 'steer_sign', 1, 'turn_cap', 1, ...
               'P', 400, ...             % [us] amplitude around 1500
               'EPS', 20, ...            % [us] compensation sign-switch ramp
               'DB_L_FWD', DB(1), 'DB_L_REV', DB(2), 'DB_R_FWD', DB(3), 'DB_R_REV', DB(4));
m.pwm.alloc_id = 0;                      % fixed 'v3' (logged in v4_ids)
m.pwm.db_L_fwd = DB(1);                  % [us] (former 'per_track' fields, not used; kept for the struct layout)
m.pwm.db_L_rev = DB(2);
m.pwm.db_R_fwd = DB(3);
m.pwm.db_R_rev = DB(4);
m.pwm.gain_L   = 1.0;
m.pwm.gain_R   = 1.0;
m.pwm.db_set_id = 2;                     % logged (v6_ids): 2 = v5_60_45_60_55

% ---------------- speed loop (speed_controller, vcmd_smoother, zk_vel_watchdog) ----------------
m.spd = struct('KFF', 1.0, 'KP', 0.3, 'KI', 0.5, ...   % [-] [-] [1/s]
               'V_POS', 0.5, 'V_NEG', 0.2, 'I_MAX', 0.2);
m.vsm = struct('A_UP', 0.15, 'A_DN', 0.30, 'A_STOP', 0.50, ...   % [m/s^2]
               'FC', 1.5);                                       % [Hz]
m.wd  = struct('V_MAX', 0.5, 'T_STALE', 0.5, 'V_CMD_MIN', 0.02); % [m/s] [s] [m/s]

% ---------------- turn W guard (turn_w_guard) ----------------
m.twg = struct('W_FLOOR', 0.07, 'FC_TURN', 2.0, 'SLEW_TURN', 1.5);   % [-] [Hz] [1/s]

% ---------------- input guard ----------------
m.ig = struct('T_READY', 1.0, ...        % [s] ZK fresh this long -> READY
              'IMU_MAX_AGE', 0.5, ...    % [s] Xsens older than this -> warning XSENS MISSING (zk_only)
              'imu_required', 0, ...     % fixed zk_only (input_guard has it in the code)
              'ori_required', 1, ...     % fixed zk_only
              'ORI_READY_AGE', 0.5, ...  % [s] ZK orientation fresher than this for READY
              'ORI_STALE_T', S.stale_T, ... % [s] no new ZK orientation this long after READY -> neutral (preset stale_T)
              'abs_required', 1);        % fixed zk_abs: READY waits for abs_ok (full, still 1 s window)

% ---------------- Line tracking (Line_Tracking_ModeTBH, 'traj' = LAW 3) ----------------
%   Fields other than LAW / CRAB_FF belonged to the removed laws v2 / los / ilos (kept for the struct layout).
m.ilos = struct('V_MIN', 0.03, 'A_ACC', 0.10, 'FC_E', 0.5, ...       % [m/s] [m/s^2] [Hz]
                'KI_E', 0.20, 'E_INT_ON', 0.03, 'E_INT_MAX', 0.03);  % [1/s] [m] [m]
lg = struct('LAW', 3, 'DELTA_N', 0.25, 'SIGMA', 0, 'EI_MAX_N', 0, 'E_ON_N', 1e3, 'HOLD', 0, 'FC_E_N', 0);
for f_ = fieldnames(lg)', m.ilos.(f_{1}) = lg.(f_{1}); end

% ---------------- Turning mode (Turning_Straight_Mode) ----------------
m.turn = struct('DELTA_T', 0.25, 'W_MIN', 0.25, 'W_MIN_FINE', 0.12, 'W_MAX', 0.35, ...  % [m] [rad/s] x3
                'K_HOLD', 0.5, 'V_HOLD_MAX', 0.03, 'FC_E_T', 0.3);                     % [1/s] [m/s] [Hz]
% Corner hold 'wp' (fixed): hold the corner waypoint along the body axis, K_HOLD [1/s], V_HOLD_MAX [m/s], HOLD_DB [m]
m.turn.hold_id = 1;                      % fixed 'wp' (logged)
m.turn.HOLD_DB = 0.005;
m.turn.K_HOLD2     = 1.5;                % former 'wp2axis' values (not used; kept for the struct layout)
m.turn.HOLD2_DB    = 0.005;
m.turn.V_HOLD2_MAX = 0.05;
m.turn.V_HOLD2_REV = 0.05;
% Turns > DIR180_DEG are driven clockwise (fixed turn_dir180 'cw'; logged turn_dir_id)
m.turn.dir180_id  = 1;
m.turn.DIR180_DEG = 150;                 % [deg]

% ---------------- turn controller v2 (turn_ctrl) ----------------
TC = struct('u_kick0', 175, 'u_kick_ramp', 60, 'u_kick_max', 280, ...   % [us], [us/s], [us] break-free kick
            'r_move', 3, 'n_move', 2, ...                               % [deg/s] on n new rate samples = rotating
            'u_run', double(U.turn_u_run_us), ...                       % [us] sliding level after breakaway (setup_run)
            'e_lead0', 0.5, 't_lead', 0.10, ...                         % cut when |e| < e_lead0 + t_lead*|rate|
            'e_fine', 2, 'u_pulse', 175, 't_pulse', 0.12, 't_wait', 0.35, ...  % fine-correction pulses
            'r_stop', 2, ...                                            % [deg/s] "stopped" (pulses, Chart exit)
            'e_kick', 15, ...                                           % [deg] |e| above -> kick, else pulse
            't_stall', 0.5, ...                                         % [s] RUN without rotation -> kick again
            'c_ccw', 62.5, 'c_cw', 57.5, ...                            % [us] replaced below (inverse of calc_pwm_v2)
            'r_back', 2, 'Ts', 0.01);                                   % [deg/s] reverse rotation -> cut; [s]
TC.t_lead = double(U.turn_t_lead_s);                            % [s] cut lead (setup_run turn_t_lead_s)
TC.t_lead_zk_extra = 0.00;                                      % [s] (turn tuning 'v3': no extra lead for the ZK rate)
% turn tuning 'v3' (N_ZK_ONLY.md section 3d): fine pulse 205 us, +15 us when a pulse moves the heading < 0.3 deg, max 250 us
TC.u_pulse = 205;                                               % [us]
TC.pulse_step = 15; TC.pulse_max = 250; TC.pulse_dmin = 0.3;    % [us] [us] [deg]
TC.t_lead = TC.t_lead + TC.t_lead_zk_extra;
% inverse of calc_pwm_v2 used by turn_ctrl: W = s*max(0, u - c)/k_u, k_u = 2*Pe, Pe = P - max(DB),
% c_ccw = (DB_R_FWD + DB_L_REV)/2, c_cw = (DB_L_FWD + DB_R_REV)/2 (turn_inv 'consistent', fixed)
Pe_ = m.pwm.P - max(DB);
TC.k_u = 2 * Pe_;
TC.c_ccw = (DB(3) + DB(2)) / 2;          % R fwd + L rev
TC.c_cw  = (DB(1) + DB(4)) / 2;          % L fwd + R rev
TC.inv_id = 1;                           % 1 consistent (logged in v6_ids)
TC.kick_id = 0;                          % turn_kick 'v3' (logged in v4_ids)
TC.small_turn_deg = 25; TC.small_pulse_us = 220; TC.small_pulse_s = 0.15; TC.small_pulse_step_us = 20;   % former 'v4' (not used)
TC.small_pulse_max_us = 340; TC.kick_max_s = 1.5; TC.small_wait_s = 0.40;
cfg.turn_ctrl = TC;
m.turn_ctrl_prm = [2 TC.u_kick0 TC.u_kick_ramp TC.u_kick_max TC.r_move TC.n_move TC.u_run ...
                   TC.e_lead0 TC.t_lead TC.e_fine TC.u_pulse TC.t_pulse TC.t_wait TC.r_stop TC.e_kick ...
                   TC.t_stall TC.c_ccw TC.c_cw TC.r_back TC.Ts TC.pulse_step TC.pulse_max TC.pulse_dmin ...
                   TC.k_u TC.kick_id TC.small_turn_deg TC.small_pulse_us TC.small_pulse_s TC.small_pulse_step_us ...
                   TC.small_pulse_max_us TC.kick_max_s TC.small_wait_s];   % entry 1 (ver 2) and 25-32 not used by INS2v8

% ---------------- crab feed-forward (Line only) ----------------
m.ilos.CRAB_FF = deg2rad(double(U.crab_ff_deg));   % [rad] psi_d = psi_d_guidance + crab_ff

% ---------------- Line guidance 'traj' (time-based rabbit, operator's law) ----------------
%   Gains = K_px / K_py / K_ptheta above (RAW, no pf.k_ct_scale). Rabbit speed = v_max_run.
%   traj_ex_max [m] saturation of ex in v_cmd only. traj_rabbit_lead_max = inf (operator's law).
cfg.traj_override = [false false];
m.traj = struct('traj_kx', m.ctrl.K_px, ...       % [1/s]      Kx  = K_px     (0.8)
                'traj_ky', m.ctrl.K_py, ...       % [rad/s/m]  Ky  = K_py     (2)
                'traj_kth', m.ctrl.K_ptheta, ...  % [1/s]      Kth = K_ptheta (2.5)
                'traj_vref', m.v_max_run, ...     % [m/s]      rabbit speed = v_max_run
                'traj_ex_max', 0.05, ...          % [m]
                'traj_rabbit_lead_max', inf);     % [m]

% ---------------- waypoint switch ('fixed') ----------------
%   switch when s_rem < 0.03 m. ID, WP_SW_MIN, T_STOP, V_APP_CAP, APP_DIST: former options, not used by 'traj'.
m.wps = struct('ID', 0, 'WP_SW_MIN', 0.01, 'T_STOP', 0.44, ...
               'V_APP_CAP', double(U.v_approach_cap), 'APP_DIST', 0.15);   % [-] [m] [s] [m/s] [m]

% ---------------- real-time pacing check ----------------
%   r = d(model time)/d(wall time) over WIN s; warning r < R_WARN for T_HOLD s; 'stop': r < R_STOP for T_HOLD s ->
%   PWM neutral (latched, reason 20). MODE 1 warn, 2 stop ('off' removed in INS2v8).
m.pace = struct('MODE', find(strcmp(char(U.pacing_check), {'off', 'warn', 'stop'})) - 1, ...
                'WIN', 2.0, 'R_WARN', 0.9, 'R_STOP', 0.8, 'T_HOLD', 2.0, 'DEC', 10);   % [-] [s] [-] [-] [s] [steps]

% ---------------- logged ids (constants except pacing / crab / u_run / t_lead) ----------------
%   v4_ids = [4, turn_alloc_id, turn_hold_id, turn_kick_id, wp_switch_id, pacing_id, crab_ff_deg, turn_u_run_us, t_lead s]
m.v4_ids = [4 m.pwm.alloc_id m.turn.hold_id TC.kick_id m.wps.ID m.pace.MODE double(U.crab_ff_deg) TC.u_run TC.t_lead];

% ---------------- turn_track_fb (monitor + turn watchdog) ----------------
m.track_gauge = 0.2886;               % [m] ASSUMED 2*k_w (vL_est / vR_est only)
m.track_gauge_measured = true;
m.ttf = struct( ...
    'ON', 0, ...                      % fixed 'off' = monitor only (estimates, stuck flags logged)
    'b', m.track_gauge, ...           % [m]    v_L = u_c - omega*b/2, v_R = u_c + omega*b/2
    'VEL_SRC', 1, ...                 % [-]    LS fit of the centre p_ctl
    'FIT_N', 8, ...                   % [samples] accepted ZK samples in the fit (~0.42 s at 19 Hz)
    'FIT_T', 0.60, ...                % [s]    oldest sample used in the fit
    'TAU_V', 0.10, ...                % [s]    low-pass of the centre speed
    'q_left', m.tag_offset(2), ...    % [m]    (not used)
    'V_STUCK', 0.015, ...             % [m/s]  track "not moving": d_i*v_i < 15 mm/s
    'T_STUCK', 0.30, ...              % [s]    ... continuously for 0.3 s -> stuck flag
    'C_MIN', 40, ...                  % [us]   detector armed only when |tc_u| >= 40 us
    'STEP', 20, 'STEP_T', 0.25, 'CAP', 200, 'C_TOT_MAX', 340, ...   % former 'on' compensation (not used)
    'T_MOVE', 0.20, 'DECAY', 200, 'OTHER_US', 60, 'K_CM', 300, 'T_CM_MAX', 40, ...
    'TIMEOUT_S', 25);                 % [s]    turn watchdog: Turning (PWM active) longer -> PWM neutral, reason 21
cfg.turn_timeout_s = m.ttf.TIMEOUT_S;
%   v6_ids = [6, turn_inv_id, db_set_id, turn_dir180_id, turn_track_fb_id, turn_hold_id, traj_ky, traj_vref, timeout]
m.v6_ids = [6 TC.inv_id m.pwm.db_set_id m.turn.dir180_id m.ttf.ON m.turn.hold_id m.traj.traj_ky m.traj.traj_vref m.ttf.TIMEOUT_S];

% ---------------- live display (setup_run section 6b: live_plots 'off' | 'timer') ----------------
cfg.live = struct('live_plots', char(U.live_plots), 'dash_rate_hz', U.dash_rate_hz, ...
                  'buffer_n', 6000);     % samples kept by the live figure (10 Hz polling -> 10 min)

% ---------------- sources (zk_vel_src, zk_mode_check, heading_src, pf_vel_src) ----------------
%   *_id fields are fixed (logged in sel_ids / v3_ids); the numeric values are used by the blocks.
m.src = struct( ...
    'zk_mode_id', 2, ...          % INSMODE 2
    'heading_src_id', 1, ...      % zk
    'theta_ref_id', 0, ...        % psi0_start (Xsens reference only)
    'zk_init_id', 2, ...          % zk_abs
    'pf_pred_id', 0, ...          % zk_vel
    'mode_check_n', 20, ...       % [samples] INSMODE 2 must show ins:1 within this many new ZK samples
    'vdp_tau', 0.3, ...           % [s]   low-pass of dpos/dt (logged vdp_*)
    'vdp_vmax', 0.5, ...          % [m/s] clip of the raw dpos/dt
    'vdp_dt_min', 0.04, ...       % [s]
    'fwd_axis_deg', -90, ...      % [deg] robot forward axis in the Xsens x-y plane (IMU -y; checked on 173447/174019)
    'tau_acc', 0.3, ...           % [s]   accelerometer low-pass (heading_hold.py)
    'tau_cf', 1.0, ...            % [s]   complementary filter: trust in gravity (heading_hold.py)
    'bias_lim_dps', 1.0, ...      % [deg/s] still start ends at the first |gz - bias| above this
    'n_bias_min', 10, ...         % [samples] minimum IMU samples in the gyro bias
    'jump_deg', 5, ...            % [deg] ZK heading step rejected unless confirmed
    'jump_confirm', 2, ...        % [samples] confirming samples needed
    'tau_rate_zk', 0.10 - 0.05, ...   % [s] low-pass of the ZK heading rate (turn tuning 'v3': 0.05)
    'dt_min_zk', 0.02, ...        % [s]
    'cmp_deg', 10 - 5, ...        % [deg] heading comparison vs Xsens: warning threshold (reference only)
    'cmp_fault', 0, ...           % zk_only: warning only
    'cs_id', 1, ...               % zk_only
    'method_id', 1, ...           % body_z
    'bz_sign', 1, ...             % [-] body-z twist sign (+1 in all 19 runs of 27-28/11, N_ZK_ONLY.md 3b)
    'abs_s', -1, 'abs_c_deg', 2.821, ...   % absolute ZK heading (gravity-up M3): theta = abs_s*atan2(R32, R31) + abs_c (fit 3f)
    'abs_n', 100, ...             % [samples] window before ARM for zk_abs (1.0 s)
    'abs_vmax', 0.02, ...         % [m/s] 'still' in the window (abs_ok)
    'off_warn_deg', 30, ...       % [deg] body-z off-axis warning
    'pf_hold_id', 1, ...          % pf_pred_hold true: no PF prediction while |v_cmd| < pf_hold_vmin
    'pf_hold_vmin', 0.01, ...     % [m/s]
    'turn_tuning_id', 1);         % v3

% ---------------- XY-stage pen compensation (block XY_PenCtrl/xy_pen_ctrl, xy_pen_ctrl_step_v7.m) ------
%   Not used by any robot-control block. Values from setup_run.m section 6 (validated there).
m.xy = struct( ...
    'enable', double(U.xy_enable), ...          % 0 no /stage/target_pos, 1 published (Enabled Subsystem in ROS_IO)
    'r_pen0', double(U.r_pen0(:).'), ...        % [m]    [fwd left] pen tip, stage at centre, rel. robot centre
    'c', double(U.xy_stage_c(:).'), ...         % [mm]   stage centre [X Y]
    'lim', double(U.xy_lim(:).'), ...           % [mm]   command clamp [min max], both axes
    'rate', double(U.xy_rate), ...              % [mm/s] command rate limit, both axes
    'first_wp', double(U.xy_first_wp), ...      % [-]    Line with wp_idx < first_wp -> stage at c (INS2v9)
    'Ts', 0.01);                                % [s]    block sample time (controller rate)
cfg.xy = m.xy;

cfg.model = m;
end

function F = v8_fixed()
% Selectors of INS2v7_XY fixed in INS2v8 = values of run 20261202_094904 (config.json "user").
    F = struct('turn_ctrl_ver', 2, ...
        'zk_mode', 2, 'heading_src', 'zk', 'zk_heading_init', 'zk_abs', 'theta_ref_mode', 'psi0_start', 'pf_pred', 'auto', ...
        'control_sensors', 'zk_only', 'zk_heading_method', 'body_z', 'pf_pred_hold', true, 'turn_tuning', 'v3', ...
        'line_guidance', 'traj', 'turn_alloc', 'v3', 'turn_hold', 'wp', 'turn_kick', 'v3', 'wp_switch', 'fixed', ...
        'turn_inv', 'consistent', 'turn_db_set', 'auto', 'turn_dir180', 'cw', 'turn_track_fb', 'off', ...
        'traj_ky_override', NaN, 'traj_vref_override', NaN, ...
        'v_approach_cap', 0.05);      % not used by 'traj' (logged in params wps.V_APP_CAP only)
end

function U = apply_fixed(U, F)
% Writes the fixed selectors into U. A fixed selector already in U with another value is an error.
    bad = {};
    for f = fieldnames(F)'
        k = f{1}; v = F.(k);
        if isfield(U, k)
            u = U.(k);
            if isstring(u), u = char(u); end
            if islogical(v), same = (islogical(u) || isnumeric(u)) && isscalar(u) && logical(u) == v;
            elseif isnumeric(v) && isscalar(v) && isnan(v), same = isnumeric(u) && (isempty(u) || (isscalar(u) && isnan(u)));
            else, same = isequal(u, v);
            end
            if ~same, bad{end + 1} = sprintf('%s (given %s, INS2v9 fixed %s)', k, val2str(u), val2str(v)); end %#ok<AGROW>
        end
        U.(k) = v;
    end
    if ~isempty(bad)
        error('params_internal:fixed', ['INS2v9 has these selectors FIXED as INS2v8 (values of run 20261202_094904); the Run is stopped:\n  - %s\n' ...
            'Use Exp\\6_zk_only_ins2v7_xy for other values.'], strjoin(bad, '\n  - '));
    end
end

function s = val2str(v)
    if ischar(v), s = ['''' v '''']; elseif isempty(v), s = '[]'; else, s = mat2str(v); end
end
