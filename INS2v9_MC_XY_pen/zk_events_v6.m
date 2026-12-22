function E = zk_events_v6(M, simOut)
%ZK_EVENTS_V2  Copy of zk_events_ins2 for the INS2v2 model (called by save_run_log_v6).
%   E.reacq   : every re-acquisition (time [s], jump [m]) (D2)
%   E.faults  : first time and code of a ZK gate fault (1 side band, 2 re-acquisition jump)
%   E.stale   : STALE episodes (start, duration [s]); E.rejects: total and per flag
%   E.att_warn_share, E.rates: summary of the attitude warning and the received rates.
    names = runlog_columns_v6(M);
    d = squeeze(simOut.runlog.Data);
    t = simOut.runlog.Time(:);
    if size(d, 1) ~= numel(t), d = d.'; end
    col = @(n) d(:, strcmp(names, n));
    E = struct();
    rq = col('zk_reacq_count'); rj = col('zk_reacq_jump');
    k = find(diff([0; rq]) > 0);
    E.reacq = struct('t_s', num2cell(t(k)), 'jump_m', num2cell(rj(k)));
    fc = col('zk_fault_code'); kf = find(fc > 0, 1);
    if isempty(kf), E.faults = struct('t_s', [], 'code', 0);
    else, E.faults = struct('t_s', t(kf), 'code', fc(kf)); end
    st = col('zk_gstate') == 3; dd = diff([0; st; 0]); a = find(dd == 1); b = find(dd == -1);
    E.stale = struct('t_s', num2cell(t(a)), 'dur_s', num2cell((b - a) * 0.01));
    rf = col('zk_rej_flags');
    E.rejects = struct('total', max([0; col('zk_rej_count')]), 'pos_gate', sum(bitand(rf, 1) > 0), ...
        'speed_gate', sum(bitand(rf, 2) > 0), 'side_band', sum(bitand(rf, 4) > 0), 'reacq_not_plausible', sum(bitand(rf, 8) > 0));
    ks = find(bitand(rf, 4) > 0);                     % side-band rejects (WARNING when side_band_fault = false)
    E.side_warn = struct('n', numel(ks), 't_s', t(ks(1:min(end, 200))));
    v = col('zk_att_valid') > 0.5;
    w = col('zk_att_warn');
    E.att_warn_share = mean(w(v));
    E.rates = struct('zk_acc_rate_median', median(col('zk_acc_rate')), 'imu_rate_median', median(col('ig_imu_rate')));
    % INS2v3 fix: robot centre p1_ctr/p2_ctr (= controller position, WP are robot-centre positions), not the raw tag
    E.wp_switch = wp_switch_events(t, col('wp_idx'), [col('p1_ctr') col('p2_ctr')], [col('wp1_p1') col('wp1_p2')], [col('wp2_p1') col('wp2_p2')]);
    E.wp_switch_position = 'robot centre p1_ctr/p2_ctr';
    % INS2v3: ZK vs Xsens heading summary (reference only), after ARM while the ZK heading is valid
    try
        ok = col('zk_hdg_ok') > 0.5; dh = col('hdg_diff'); k1 = find(ok, 1);
        am = col('abs_minus_xs'); ti = col('theta_init'); as = col('abs_std'); ao = col('abs_ok');
        E.zk_xsens = struct('hdg_diff_rms_deg', sqrt(mean(dh(ok).^2)), 'hdg_diff_max_deg', max(abs(dh(ok))), ...
            'abs_minus_xs_arm_deg', am(k1), 'theta_init_deg', rad2deg(ti(k1)), ...
            'abs_std_arm_deg', as(k1), 'abs_ok_arm', ao(k1), ...
            'offaxis_bz_max_deg', max(col('zk_offaxis_bz')), 'jump_rejects', max(col('zk_hdg_rej')), ...
            'imu_warn_s', 0.01 * nnz(col('ig_imu_warn') > 0.5), 'ori_stale_s', 0.01 * nnz(col('ig_ori_stale') > 0.5));
    catch ME
        E.zk_xsens_error = ME.message;
    end
end

function W = wp_switch_events(t, wi, p, wp1, wp2)
% One entry per waypoint switch (wp_idx increases; switch radius 0.03 m in the Chart).
%   wp_reached = [p1 p2] target of the segment before the switch; p_switch = position at the switch step
%   (p1, p2 from the ACCEPTED ZK sample); p_1s = position 1.0 s later (or at the end of the log);
%   along_1s_m = displacement over that 1 s projected on the direction of the finished segment
%   (+ = continued past the waypoint = overshoot); s_rem_switch_m = along-track distance left at the switch;
%   past_wp_1s_m = how far beyond the waypoint plane the robot is 1 s after the switch.
    k = find(diff(wi) > 0) + 1;
    W = struct('t_s', {}, 'wp_idx_new', {}, 'wp_reached', {}, 'p_switch', {}, 'p_1s', {}, ...
               's_rem_switch_m', {}, 'along_1s_m', {}, 'past_wp_1s_m', {}, 'dist_1s_m', {});
    for j = 1:numel(k)
        i0 = k(j) - 1;                                  % last step of the finished segment
        i1 = find(t >= t(k(j)) + 1.0, 1); if isempty(i1), i1 = numel(t); end
        a = wp1(i0, :); b = wp2(i0, :); d = b - a; L = norm(d);
        if L < 1e-9, u = [0 0]; else, u = d / L; end
        W(j).t_s = t(k(j)); W(j).wp_idx_new = wi(k(j)); W(j).wp_reached = b;
        W(j).p_switch = p(k(j), :); W(j).p_1s = p(i1, :);
        W(j).s_rem_switch_m = (b - p(k(j), :)) * u';
        W(j).along_1s_m = (p(i1, :) - p(k(j), :)) * u';
        W(j).past_wp_1s_m = (p(i1, :) - b) * u';
        W(j).dist_1s_m = norm(p(i1, :) - p(k(j), :));
    end
end
