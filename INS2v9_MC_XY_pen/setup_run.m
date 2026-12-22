function cfg = setup_run(ovr)
%SETUP_RUN  THE ONLY FILE YOU EDIT before a run of Tracked_UGV_ZeroKey_INS2v9_20261207 (INS2v9).
%
%   Folder: Exp\8_zk_only_ins2v9. INS2v9 (2026-12-07, owner) = INS2v8 (Exp\7_zk_only_ins2v8_simple, copied) plus ONE change:
%   the XY stage stays at its centre on the Line legs before target WP xy_first_wp (section 8; 2 = no pen
%   motion on Start -> WP1). xy_first_wp = 1 gives INS2v8 bit-exact. Build: 00_admin\ins2v9_build_20261207.
%
%   INS2v8 (Exp\7_zk_only_ins2v8_simple) = INS2v7_XY (Exp\6_zk_only_ins2v7_xy) with every selector fixed to the
%   value of the reference run 20261202_094904 and the unused branches removed (00_admin\ins2v8_build_20261204).
%   Behaviour with the same settings = INS2v7_XY bit-exact (offline replay of the pf-43 runs).
%   INS2v8 stays in Exp\7 as the fallback (INS2v7_XY in Exp\6). cd to Exp\8_zk_only_ins2v9 and keep Exp\1 ... Exp\7 OFF the
%   MATLAB path (HOWTO_RUN.md, section 1): the path guard below stops the Run otherwise.
%
%   Fixed in INS2v8 (no setting any more; written into config.json "user" as before):
%     control_sensors zk_only, zk_mode 2 (gateway INSMODE 2), heading ZK body_z with absolute init zk_abs
%     (robot STILL >= 1 s before ARM), PF prediction zk_vel + pf_pred_hold,
%     line_guidance traj (Ky 2, v_ref = v_max_run), turn controller v2 (turn_ctrl_ver 2, kick v3, tuning v3),
%     turn_alloc v3 with deadband 60/45/60/55 us (turn_inv consistent), turn_hold wp, turn_dir180 cw,
%     turn_track_fb off (monitor + 25 s turn watchdog), wp_switch fixed.
%   Settings kept (owner 2026-12-04): use_pos_filter 0/1, live_plots off/timer, safety_preset, pacing_check warn/stop, XY stage.
%
%   Edit the values in the USER SETTINGS sections below, SAVE, then press Run in the model.
%   The model's InitFcn calls setup_run at every Run: the values are checked, the robot parameters
%   are built (params_internal.m), and a summary table is printed in the Command Window.
%   A wrong value stops the Run with a message (nothing is sent to the robot).
%
%   Gains, filter constants and thresholds are NOT here: they are in params_internal.m (do not edit
%   for normal runs). No other file sets model parameters.
%
%   cfg = setup_run()   returns the resolved configuration without touching the base workspace
%                       (offline replay / tests).
%   setup_run(ovr)      TESTS ONLY: fields of struct ovr replace the user settings below (offline replay harness).
%                       A fixed selector in ovr with another value stops (params_internal.m).

%% ===================== USER SETTINGS =====================================================

%% 1. Run note / tag (free text, saved in config.json of the run log)
U.note = 'INS2v9';

%% 2. Waypoints [z x] in m, in driving order. Row 1 = start. Robot-centre positions (tag_offset is set).
%   z = height on the wall (+ = up, toward the ceiling) = p1
%   x = horizontal on the wall (+ = LEFT when you face the wall) = p2
%   The robot first drives to row 1, then follows row 1 -> row 2 -> ... -> last row, then stops. 2 to 20 rows.
%   Out-and-back of the reference run 20261202_094904:
U.WP = [
    0.200   1.000
    0.200  -1.500
    % 0.200   1.000
];
%   Reversed out-and-back (last setting of Exp\6 setup_run.m, 12-02 afternoon): uncomment
% U.WP = [
%     0.19659  -1.48019
%     0.20096   1.00821
%     0.19659  -1.48019
% ];

%% 3. Position source for the controller (p_hat and raw are both computed and logged)
%   0 = gated raw ZeroKey (step-gate output)
%   1 = PF_filter output p_hat (position filter; run 20261202_094904)
%   Post-run figures: 0 -> raw only; 1 -> raw and p_hat.
U.use_pos_filter = 1;

%% 3b. ZeroKey tag offset [fwd left] in m (tag position relative to the robot turning centre)
%   fwd  + = tag ahead of the centre,  left + = tag on the robot's left.
U.tag_offset = [0.16425 -0.00129];

%% 4. Speed limit (every mode; also the rabbit speed of the Line law 'traj')
U.v_max_run = 0.080;       % [m/s]

%% 5. Safety preset
%   'test' = operator-supervised test (settings of runs 20261127_173447 / 174019):
%            gate_stop 0, stale_T 3.0 s, reacq_hold 0 s, side_band_fault false, reacq_fault_max 1.00 m
%   'full' = all position safety checks stop the robot:
%            gate_stop 1, stale_T 0.5 s, reacq_hold 1.0 s, side_band_fault true, reacq_fault_max 0.20 m
U.safety_preset = 'test';

%% 6. Turn and Line tuning (values of run 20261202_094904)
%   turn_u_run_us   RUN level of the in-place turn [us], 80..200
%   turn_t_lead_s   cut lead of the turn [s], 0.05..0.40 (rate * t_lead = heading where the RUN level is cut);
%                   offline optimum: u_run 102 -> 0.15 s | 120 -> 0.18 s | 140 -> 0.20 s | 160 -> 0.20 s
%   crab_ff_deg     crab feed-forward on Line [deg], -10..10
%   (v_approach_cap is not used by the Line law 'traj': removed, fixed 0.05 in config.json)
U.turn_u_run_us  = 140;
U.turn_t_lead_s  = 0.20;
U.crab_ff_deg    = 2.5; % 3.5 deg to 2.0 deg because

%% 6b. Dashboard
%   The live status (banner READY / FAULT / STALE, armed, mode, WP, rates) is always shown by the dashboard blocks.
%   live_plots = 'off'   : no live figure; figures are drawn after the run
%                'timer' : live trajectory / velocity figure, drawn by a MATLAB timer (outside the simulation loop)
%                          at dash_rate_hz
U.live_plots   = 'off';
U.dash_rate_hz = 2;       % [Hz] 0.5 to 5 (10 Hz slowed the Run to sim/wall 0.91)

%% 7. Real-time pacing check (model time vs wall clock over 2 s)
%   'warn' = r < 0.9 for 2 s -> banner REAL-TIME PACING (warning only)
%   'stop' = also r < 0.8 for 2 s -> PWM neutral (reason 20)
U.pacing_check = 'warn';

%% 8. XY stage (pen compensation only; robot control is NOT changed by these values)
%   The stage target is computed from the controller position p_hat and the controller heading psi. In Line_Tracking
%   the target moves the pen onto the current segment WP_prev -> WP_target; in every other mode the target is the
%   stage centre. Then: clamp to xy_lim, then rate limit xy_rate. Stage axes: X = robot forward, Y = robot left.
%   xy_enable    0 = /stage/target_pos is NOT published (stage node on the NUC not needed)
%                1 = stage active: /stage/target_pos (geometry_msgs/Point, mm) published at 20 Hz
%   r_pen0       [fwd left] m, pen tip with the stage at its centre, relative to the robot centre
%   xy_stage_c   [X Y] mm, stage centre
%   xy_lim       [min max] mm, command clamp, both axes (travel 0 ... 50.8)
%   xy_rate      mm/s, command rate limit, both axes
%   xy_first_wp  Line legs with target WP index >= xy_first_wp move the pen; earlier Line legs keep the stage at
%                xy_stage_c (as in Goto / Turning / Stop). 2 = Start -> WP1 not drawn (INS2v9, owner 2026-12-07);
%                1 = every Line leg (INS2v8 behaviour).
U.xy_enable  = 1;
U.r_pen0 = [0.02467 0.00204]; %update 20261208; %is not verified % [fwd left] m, pen tip at stage 25.4/25.4
U.xy_stage_c = [25.4 25.4];        % mm
U.xy_lim     = [0 50];             % mm
U.xy_rate    = 30;                 % mm/s
U.xy_first_wp = 2;                 % 2 = stage idle on Start -> WP1 (INS2v9); 1 = as INS2v8

%% ===================== END OF USER SETTINGS ==============================================
% (Nothing below needs editing.)

path_guard();                                       % stops the Run if Exp\1 ... Exp\7 files would be used
if nargin >= 1 && isstruct(ovr)                     % tests only (offline replay harness)
    for f = fieldnames(ovr)', U.(f{1}) = ovr.(f{1}); end
end
validate_user(U);                                   % stops the Run with a clear message on error
cfg = params_internal(U);                           % all internal parameters; fixed selectors checked there
me =[mfilename('fullpath') '.m'];
cfg.setup_file = me;
cfg.setup_text = fileread(me);                      % exact file used for this Run (copied to the log)
cfg.resolved_at = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
if nargout > 0
    return
end
% ---- apply: the model reads ONLY these base-workspace variables ----
assignin('base', 'ins2v2', cfg.model);              % numeric parameter struct used by the blocks
assignin('base', 'arm_cmd', cfg.model.arm_cmd);     % live variable of the ARM switch (starts ARMED)
assignin('base', 'ins2v2_cfg', cfg);                % full resolved configuration (log, plots)
print_summary(cfg);
end

%% ===================== validation ========================================================
function validate_user(U)
    e = {};
    W = U.WP;
    if ~isnumeric(W) || ~isreal(W) || size(W, 2) ~= 2 || size(W, 1) < 2 || size(W, 1) > 20
        e{end + 1} = sprintf('WP must be a numeric N x 2 matrix [z x] with 2 to 20 rows (now %s %s).', ...
            mat2str(size(W)), class(W));
    elseif any(~isfinite(W(:)))
        e{end + 1} = 'WP contains NaN or Inf.';
    else
        if any(abs(W(:)) > 10)
            e{end + 1} = sprintf('WP value %.3f m is outside +-10 m (units are metres).', max(abs(W(:))));
        end
        d = hypot(diff(W(:, 1)), diff(W(:, 2)));
        k = find(d < 0.03, 1);
        if ~isempty(k)
            e{end + 1} = sprintf('WP rows %d and %d are closer than 0.03 m (waypoint switch distance).', k, k + 1);
        end
    end
    if ~isnumeric(U.use_pos_filter) || ~isscalar(U.use_pos_filter) || ~ismember(U.use_pos_filter, [0 1])
        e{end + 1} = 'use_pos_filter must be 0 (gated raw ZeroKey) or 1 (PF_filter).';
    end
    e = check_text(e, U.live_plots, 'live_plots', {'off', 'timer'});
    if ~isnumeric(U.dash_rate_hz) || ~isscalar(U.dash_rate_hz) || ~(U.dash_rate_hz >= 0.5 && U.dash_rate_hz <= 5)
        e{end + 1} = 'dash_rate_hz must be between 0.5 and 5 Hz (faster slows the Run: sim/wall 0.91 at 10 Hz).';
    end
    t = U.tag_offset;
    if ~isnumeric(t) || numel(t) ~= 2 || any(~isfinite(t))
        e{end + 1} = 'tag_offset must be [fwd left] in m (2 numbers).';
    elseif norm(t) >= 0.3
        e{end + 1} = sprintf('|tag_offset| = %.3f m must be < 0.3 m (units are metres).', norm(t));
    end
    if ~isscalar(U.v_max_run) || ~(U.v_max_run > 0 && U.v_max_run <= 0.20)
        e{end + 1} = 'v_max_run must be > 0 and <= 0.20 m/s.';
    end
    e = check_text(e, U.safety_preset, 'safety_preset', {'test', 'full'});
    if ~(ischar(U.note) || isstring(U.note))
        e{end + 1} = 'note must be text.';
    end
    e = check_text(e, U.pacing_check, 'pacing_check', {'warn', 'stop'});
    if ~isnumeric(U.turn_u_run_us) || ~isscalar(U.turn_u_run_us) || ~(U.turn_u_run_us >= 80 && U.turn_u_run_us <= 200)
        e{end + 1} = 'turn_u_run_us must be a number between 80 and 200 us (094904: 140).';
    end
    if ~isnumeric(U.turn_t_lead_s) || ~isscalar(U.turn_t_lead_s) || ~(U.turn_t_lead_s >= 0.05 && U.turn_t_lead_s <= 0.40)
        e{end + 1} = 'turn_t_lead_s must be a number between 0.05 and 0.40 s (094904: 0.20).';
    end
    if ~isnumeric(U.crab_ff_deg) || ~isscalar(U.crab_ff_deg) || ~isfinite(U.crab_ff_deg) || abs(U.crab_ff_deg) > 10
        e{end + 1} = 'crab_ff_deg must be a number between -10 and +10 deg (094904: 3.5).';
    end
    % ---- XY stage (section 8) ----
    isnum = @(v, n) isnumeric(v) && isreal(v) && numel(v) == n && all(isfinite(v(:)));
    if ~(isnum(U.xy_enable, 1) && ismember(U.xy_enable, [0 1]))
        e{end + 1} = 'xy_enable must be 0 (no stage topic) or 1 (stage active).';
    end
    if ~isnum(U.r_pen0, 2)
        e{end + 1} = 'r_pen0 must be [fwd left] in m (2 finite numbers).';
    elseif norm(U.r_pen0) >= 0.3
        e{end + 1} = sprintf('|r_pen0| = %.3f m must be < 0.3 m (units are metres).', norm(U.r_pen0));
    end
    lim_ok = isnum(U.xy_lim, 2) && U.xy_lim(1) >= 0 && U.xy_lim(2) <= 50.8 && U.xy_lim(1) < U.xy_lim(2);
    if ~lim_ok
        e{end + 1} = 'xy_lim must be [min max] mm with 0 <= min < max <= 50.8 (stage travel).';
    end
    if ~isnum(U.xy_stage_c, 2)
        e{end + 1} = 'xy_stage_c must be [X Y] mm (2 finite numbers).';
    elseif lim_ok && any(U.xy_stage_c < U.xy_lim(1) | U.xy_stage_c > U.xy_lim(2))
        e{end + 1} = sprintf('xy_stage_c %s mm must be inside xy_lim %s mm.', mat2str(U.xy_stage_c), mat2str(U.xy_lim));
    end
    if ~(isnum(U.xy_first_wp, 1) && U.xy_first_wp >= 1 && U.xy_first_wp <= 20 && U.xy_first_wp == round(U.xy_first_wp))
        e{end + 1} = 'xy_first_wp must be an integer 1 ... 20 (2 = stage idle on Start -> WP1, 1 = as INS2v8).';
    end
    if ~(isnum(U.xy_rate, 1) && U.xy_rate > 0 && U.xy_rate <= 100)
        e{end + 1} = 'xy_rate must be > 0 and <= 100 mm/s (stage speed 100 mm/s).';
    end
    if ~isempty(e)
        error('setup_run:invalid', ['setup_run.m: %d error(s), the Run is stopped:\n  - %s\n' ...
            'Fix setup_run.m, save, press Run again.'], numel(e), strjoin(e, '\n  - '));
    end
end

%% ===================== summary ============================================================
function print_summary(c)
    u = c.user; m = c.model;
    fprintf('\n==================== setup_run: Run configuration (INS2v9) ====================\n');
    fprintf('  %-16s %s\n', 'model', c.model_name);
    fprintf('  %-16s %s\n', 'folder', fileparts(which('setup_run')));
    fprintf('  %-16s %s\n', 'note', u.note);
    fprintf('  %-16s %d rows [z x] m: %s\n', 'waypoints', size(u.WP, 1), mat2str(u.WP, 4));
    src = {'gated raw ZeroKey', 'PF_filter (p_hat)'};
    fprintf('  %-16s %d = %s\n', 'position source', u.use_pos_filter, src{u.use_pos_filter + 1});
    fprintf('  %-16s [%.3f %.3f] m (fwd left)  -> WP = robot centre\n', 'tag offset', u.tag_offset);
    fprintf('  %-16s live plots: %s%s\n', 'dashboard', u.live_plots, ternary(strcmp(u.live_plots, 'timer'), sprintf(' (%.1f Hz)', u.dash_rate_hz), ''));
    fprintf('  %-16s %s  (gate_stop %d, stale_T %.1f s, reacq_hold %.1f s, side_band_fault %d, reacq_fault_max %.2f m)\n', ...
        'safety preset', upper(u.safety_preset), m.zk_gate.gate_stop, m.zk_gate.stale_T, m.zk_gate.reacq_hold, ...
        c.safety.side_band_fault, c.safety.reacq_fault_max);
    fprintf('  %-16s %.2f m/s (also the traj rabbit speed)\n', 'speed limit', u.v_max_run);
    fprintf('  %-16s ZK only, INSMODE 2, heading body_z + zk_abs, PF pred zk_vel + hold, traj Ky %g, turn v2 kick v3, hold wp, 180 deg cw\n', ...
        'fixed', m.traj.traj_ky);
    fprintf('  %-16s u_run %g us | t_lead %.2f s | crab_ff %+.1f deg | pacing %s | turn timeout %g s\n', ...
        'tuning', u.turn_u_run_us, c.turn_ctrl.t_lead, u.crab_ff_deg, u.pacing_check, m.ttf.TIMEOUT_S);
    fprintf('  %-16s deadband [L fwd L rev R fwd R rev] = [%g %g %g %g] us | turn_ctrl k_u %g, c_ccw %g, c_cw %g\n', ...
        'allocation', m.pwm.DB_L_FWD, m.pwm.DB_L_REV, m.pwm.DB_R_FWD, m.pwm.DB_R_REV, c.turn_ctrl.k_u, c.turn_ctrl.c_ccw, c.turn_ctrl.c_cw);
    xy = c.xy;
    fprintf('  %-16s xy_enable %d (%s) | r_pen0 [%.4f %.4f] m | centre [%.1f %.1f] mm | clamp [%.1f %.1f] mm | rate %g mm/s | pen from target WP %d\n', ...
        'XY stage', xy.enable, ternary(xy.enable == 1, '/stage/target_pos published', 'no stage topic'), xy.r_pen0, ...
        xy.c, xy.lim, xy.rate, xy.first_wp);
    if xy.enable == 1
        fprintf(2, '[setup_run] xy_enable = 1: start the stage node on the NUC (TS) and wait for "Homing done" before Run.\n');
        % pen node (pen_servo_study_20261204/draft/pen_logic_node.py): sim_version v9 only when Start -> WP1 is idle
        sv = ternary(xy.first_wp >= 2, 'v9', 'v8');
        fprintf('  %-16s with pen: TP = python3 pen_logic_node.py --ros-args -p sim_version:=%s -p centre_x:=%.4f -p centre_y:=%.4f -p xy_rate:=%.1f\n', ...   % floats: ROS 2 parameter types are double
            'pen node', sv, xy.c(1), xy.c(2), xy.rate);
    end
    fprintf(2, '[setup_run] line_guidance = traj: TIME-BASED reference. The rabbit leaves WP1 at Line entry at %.3f m/s even if the robot is held back; start each leg at WP1.\n', m.traj.traj_vref);
    fprintf('  %-16s Xsens = reference only (logged, compared, warning 5 deg); never stops the robot\n', 'zk_only');
    fprintf('  %-16s zk_abs: keep the robot STILL for >= 1 s before ARM (READY)\n', '');
    fprintf('===============================================================================\n');
    if strcmp(u.safety_preset, 'test')
        fprintf(2, '[setup_run] SAFETY PRESET = TEST: position faults only warn. Operator with RC CH6 kill must supervise.\n');
    end
end

function s = ternary(c, a, b)
    if c, s = a; else, s = b; end
end

function e = check_text(e, v, name, allowed)
    if ~(ischar(v) || isstring(v)) || ~ismember(char(v), allowed)
        e{end + 1} = sprintf('%s must be %s.', name, strjoin(strcat('''', allowed, ''''), ' or '));
    end
end

%% ===================== path guard ===========================================================
function path_guard()
% Exp\1 ... Exp\7 (INS2v2 ... INS2v8) all contain setup_run.m / params_internal.m. The Run is stopped unless both
% resolve to THIS folder, none of Exp\1 ... Exp\6 is on the MATLAB path, and the current folder is not one of them.
    here = fileparts(mfilename('fullpath'));
    msg = '';
    f1 = which('setup_run'); f2 = which('params_internal');
    if ~strcmpi(fileparts(f1), here) || ~strcmpi(fileparts(f2), here)
        msg = sprintf('setup_run -> %s\n  params_internal -> %s', f1, f2);
    end
    p = strsplit(path, pathsep);
    for d = {'1_zerokey_xsens_imu', '2_zk_only_ins2v3', '3_zk_only_ins2v4', '4_zk_only_ins2v5', '5_zk_only_ins2v6', '6_zk_only_ins2v7_xy', '7_zk_only_ins2v8_simple'}
        bad = p(contains(lower(p), lower(fullfile('Exp', d{1}))));
        if ~isempty(bad)
            msg = [msg sprintf('\n  Exp\\%s on the MATLAB path: %s', d{1}, strjoin(bad, '; '))]; %#ok<AGROW>
        end
        if strcmpi(pwd, fullfile(fileparts(here), d{1}))
            msg = [msg sprintf('\n  current folder is Exp\\%s', d{1})]; %#ok<AGROW>
        end
    end
    if ~isempty(msg)
        error('setup_run:path', ['INS2v9 PATH GUARD: the Run is stopped (nothing sent).\n  %s\n' ...
            '  -> cd to Exp\\8_zk_only_ins2v9 and remove Exp\\1 ... Exp\\7 from the path (rmpath), see HOWTO_RUN.md section 1.'], msg);
    end
end
