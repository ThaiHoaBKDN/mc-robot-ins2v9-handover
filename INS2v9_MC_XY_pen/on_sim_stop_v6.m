function on_sim_stop_v6(M)
%ON_SIM_STOP_V2  StopFcn of Tracked_UGV_ZeroKey_INS2v7_XY_20261201 (INS2v7_XY; file name kept from INS2v6). Saves the log first, then draws the figures.
%
%   A log is saved only for a Run started by on_sim_start_v6 (token ins2v2_run) whose 'out' starts after that
%   Run's InitFcn. Update Diagram / compile / an old 'out' -> nothing is written.
%   Base-workspace switches (default if absent):  SKIP_RUN_LOG = true, SKIP_FINAL_PLOT = true.
    if nargin < 1 || isempty(M), M = bdroot(gcs); end
    try, dash_timer_v6('stop'); catch, end

    tok = [];
    try
        if evalin('base', 'exist(''ins2v2_run'', ''var'')') == 1, tok = evalin('base', 'ins2v2_run'); end
    catch
    end
    if isempty(tok) || ~isstruct(tok) || ~strcmp(tok.model, M)
        return                                      % compile/term or Update Diagram: no Run token
    end
    evalin('base', 'clear ins2v2_run');             % one log per token

    out = [];
    try
        if evalin('base', 'exist(''out'', ''var'')') == 1, out = evalin('base', 'out'); end
    catch
    end
    if ~is_this_run(out, M, tok)
        warning('on_sim_stop_v6:noout', 'No simulation output of this Run in ''out'': nothing saved.');
        return
    end

    logDir = '';
    if ~get_flag('SKIP_RUN_LOG', false)
        try
            logDir = save_run_log_v6(M, out, tok.cfg);
        catch ME
            warning('on_sim_stop_v6:log', 'Saving the log failed: %s', ME.message);
        end
    end
    try
        print_zk_xsens_summary(M, out);             % INS2v3: ZK vs Xsens heading (reference only)
    catch ME
        warning('on_sim_stop_v6:summary', 'ZK vs Xsens summary failed: %s', ME.message);
    end
    try
        print_zk_pf_summary(M, out);                % INS2v7_XY (2026-12-02): ZeroKey pf 43 share, warning if not converged
    catch ME
        warning('on_sim_stop_v6:pf', 'ZK pf summary failed: %s', ME.message);
    end
    if ~get_flag('SKIP_FINAL_PLOT', false) && ~isempty(logDir)
        try
            plot_final_results_v6(logDir);
        catch ME
            warning('on_sim_stop_v6:plot', ['Result figures failed (the log is already saved): %s\n' ...
                '  -> redraw later: plot_final_results_v6(''%s'')'], ME.message, logDir);
        end
    end
end

function print_zk_xsens_summary(M, out)
% Post-run summary (INS2v3): controller (ZK) heading vs Xsens heading after ARM, and zk_abs vs Xsens gravity at ARM.
    names = runlog_columns_v6(M);
    d = squeeze(out.runlog.Data); t = out.runlog.Time(:);
    if size(d, 1) ~= numel(t), d = d.'; end
    col = @(n) d(:, strcmp(names, n));
    ok = col('zk_hdg_ok') > 0.5;
    if ~any(ok), fprintf('[INS2v3] ZK heading never valid (no ARM): no ZK vs Xsens summary.\n'); return, end
    dh = col('hdg_diff'); k1 = find(ok, 1);
    am = col('abs_minus_xs'); as = col('abs_std'); ao = col('abs_ok'); ti = col('theta_init'); ids = col('control_sensors_id');
    md = col('mode_line') > 0.5;
    fprintf('\n[INS2v3] control_sensors %s | heading vs Xsens (reference only, Xsens aligned at ARM):\n', ...
        ternary(ids(end) > 0.5, 'zk_only', 'zk_xsens'));
    fprintf('  all after ARM: RMS %.2f deg, max %.2f deg | Line: RMS %.2f deg, max %.2f deg | warn > cmp_deg: %.1f s\n', ...
        sqrt(mean(dh(ok).^2)), max(abs(dh(ok))), sqrt(mean(dh(ok & md).^2)), max([0; abs(dh(ok & md))]), 0.01 * nnz(col('hdg_warn') > 0.5));
    fprintf('  at ARM: theta_init %.2f deg | zk_abs - Xsens gravity heading %.2f deg (window std %.3f deg, still %d)\n', ...
        rad2deg(ti(k1)), am(k1), as(k1), ao(k1));
    fprintf('  ZK body-z off-axis max %.1f deg | jump rejects %d | Xsens missing (warning) %.1f s | ZK orientation stale %.1f s\n\n', ...
        max(col('zk_offaxis_bz')), max(col('zk_hdg_rej')), 0.01 * nnz(col('ig_imu_warn') > 0.5), 0.01 * nnz(col('ig_ori_stale') > 0.5));
end

function print_zk_pf_summary(M, out)
% INS2v7_XY (2026-12-02): one line 'ZK pf: 43 = xx.x % (dominant NN)' (+ warning) from zk_pf_stats_v7 / zk_pf_print_v7.
    names = runlog_columns_v6(M);
    d = squeeze(out.runlog.Data); t = out.runlog.Time(:);
    if size(d, 1) ~= numel(t), d = d.'; end
    col = @(n) d(:, strcmp(names, n));
    if ~any(strcmp(names, 'zk_pf')), zk_pf_print_v7(zk_pf_stats_v7(t, [], [], [])); return, end
    md = zeros(numel(t), 1); md(col('mode_goto_start') > 0.5) = 1; md(col('mode_turning') > 0.5) = 2;
    md(col('mode_line') > 0.5) = 3; md(col('mode_stop') > 0.5) = 4;
    st = []; if any(strcmp(names, 'zk_stamp')), st = col('zk_stamp'); end
    zk_pf_print_v7(zk_pf_stats_v7(t, col('zk_pf'), st, md));
end

function s = ternary(c, a, b)
    if c, s = a; else, s = b; end
end

function tf = is_this_run(out, M, tok)
    tf = false;
    if ~isa(out, 'Simulink.SimulationOutput'), return, end
    try
        if ~strcmp(out.SimulationMetadata.ModelInfo.ModelName, M), return, end
        % 2026-12-01 fix (run 1 of INS2v7_XY lost its log): WallClockTimestampStart is taken BEFORE the InitFcn, and
        % the InitFcn (setup_run + compile) can take > 2 s (21:22:59 start vs 21:23:02 resolved_at), so the old test
        % "start >= resolved_at - 2 s" rejected the output of this very Run. New test: this Run's output ENDS after
        % its InitFcn; an 'out' of an earlier Run ended before this InitFcn and is still rejected.
        t1 = datetime(out.SimulationMetadata.TimingInfo.WallClockTimestampStop, 'InputFormat', 'yyyy-MM-dd HH:mm:ss');
        tr = datetime(tok.resolved_at, 'InputFormat', 'yyyy-MM-dd HH:mm:ss');
        tf = t1 >= tr;                              % out of THIS Run (ended at/after its InitFcn)
    catch
    end
end

function v = get_flag(name, default)
    v = default;
    try
        if evalin('base', sprintf('exist(''%s'', ''var'')', name)) == 1
            v = logical(evalin('base', name));
        end
    catch
    end
end
