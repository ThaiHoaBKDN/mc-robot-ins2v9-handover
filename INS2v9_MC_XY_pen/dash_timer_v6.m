function dash_timer_v6(action, M, cfg)
%DASH_TIMER_V2  Live trajectory / velocity figure of the INS2v2 model (live_plots = 'timer' in setup_run.m).
%
%   dash_timer_v6('start', M, cfg)   called by on_sim_start_v6
%   dash_timer_v6('stop')            called by on_sim_stop_v6 (also safe when nothing runs)
%
%   No MATLAB graphics in the simulation loop: a MATLAB timer (wall clock) polls the output of block
%   <M>/Dashboard/DASH_live through its RuntimeObject at 10 Hz into a bounded buffer (cfg.live.buffer_n samples)
%   and redraws at cfg.live.dash_rate_hz. Waypoints come from cfg (setup_run.m of this Run).
%   DASH_live = [time p1_ctl p2_ctl yaw V_command V_output omega_command w_output cross_track_err banner wp_index].
%
%   INS2v7_XY (2026-12-01), timer/.m only (no model change):
%   - Layout 2 x 2: row 1 (both columns) wall XZ plane (x = p2, + left facing the wall; z = p1): WP line, robot path,
%     pen path (est.), current position; row 2: V / V_cmd and omega / omega_cmd vs sim time. Updated in place.
%   - Pen path, same formula as plot_final_results_v6: p_pen = p_tag + R(psi)*(r_pen0 - tag_offset + (s - xy_stage_c)/1000),
%     Line_Tracking samples only. Logging/RL_Mux is virtual and its To Workspace block is removed by block reduction,
%     so the runlog has NO run-time data. All pen inputs are read in the same tick from the one non-virtual block that
%     has them on its ports, XY_PenCtrl/xy_pen_ctrl (MATLAB Function): inputs p1_tag, p2_tag, psi, mode, outputs s_cmd,
%     stage_pos_age; ports resolved by NAME once at 'start'. The measured /stage/pos (stage_pos_X/Y) only passes
%     virtual blocks and is NOT readable live without a model change: the live pen uses s = s_cmd (the stage
%     command; the post-run figure uses the measured /stage/pos).
%   - Fail-safe: anything missing -> no pen line, ONE warning; the timer never throws. Rate unchanged (dash_rate_hz).
    S = [];                                          % state shared with the nested timer callbacks of this 'start' call
    switch action
        case 'start'
            stop_all();
            S = struct('M', M, 'blk', [M '/Dashboard/DASH_live'], 'n', 0, 'N', cfg.live.buffer_n, ...
                'buf', nan(cfg.live.buffer_n, 11), 'tick', 0, 'every', max(1, round(10 / cfg.live.dash_rate_hz)));
            S.pen = pen_setup(M, cfg);
            S.pbuf = nan(cfg.live.buffer_n, 6);       % [p1_tag p2_tag psi s_cmd_X s_cmd_Y mode_line] (pen_read)
            S.fig = make_figure(cfg);
            t = timer('Name', 'ins2v2_live_timer', 'Tag', 'ins2v2_live_timer', 'Period', 0.1, ...
                'ExecutionMode', 'fixedSpacing', 'BusyMode', 'drop', 'TimerFcn', @(~, ~) on_tick(), 'UserData', @redraw);
            start(t);
        case 'stop'
            t = timerfindall('Tag', 'ins2v2_live_timer');
            for j = 1:numel(t), try, feval(t(j).UserData); catch, end, end   % final redraw
            stop_all();
    end

    function on_tick()
        try
            rto = get_param(S.blk, 'RuntimeObject');
            if isempty(rto), return, end
            v = double(rto.OutputPort(1).Data(:).');
        catch
            return                                   % model not running / not compiled yet
        end
        if numel(v) ~= size(S.buf, 2), return, end   % 2026-12-01: no data yet (1x0 during init) -> skip, never throw
        if S.n > 0 && v(1) <= S.buf(mod(S.n - 1, S.N) + 1, 1), return, end   % no new sim time
        S.n = S.n + 1; S.buf(mod(S.n - 1, S.N) + 1, :) = v;
        if S.pen.ok, S.pbuf(mod(S.n - 1, S.N) + 1, :) = pen_read(); end
        S.tick = S.tick + 1;
        if mod(S.tick, S.every) == 0, redraw(); end
    end

    function redraw()
        try
            if S.n == 0 || ~isgraphics(S.fig.f), return, end
            k = mod((S.n - min(S.n, S.N):S.n - 1), S.N) + 1;   % chronological order of the ring buffer
            B = S.buf(k, :);
            set(S.fig.traj, 'XData', B(:, 3), 'YData', B(:, 2));
            set(S.fig.now, 'XData', B(end, 3), 'YData', B(end, 2));
            set(S.fig.vc, 'XData', B(:, 1), 'YData', B(:, 5)); set(S.fig.va, 'XData', B(:, 1), 'YData', B(:, 6));
            set(S.fig.wc, 'XData', B(:, 1), 'YData', B(:, 7)); set(S.fig.wa, 'XData', B(:, 1), 'YData', B(:, 8));
            t1 = B(end, 1); xl = [max(0, t1 - 30) max(30, t1)];
            set([S.fig.ax2 S.fig.ax3], 'XLim', xl);
            S.fig.ttl.String = sprintf('t = %.1f s   WP %d   psi %+.0f deg   banner code %d', t1, B(end, 11), B(end, 4) * 180 / pi, B(end, 10));
        catch
            return
        end
        if S.pen.ok
            try
                P = S.pbuf(k, :);
                cs = cos(P(:, 3)); sn = sin(P(:, 3));
                o1 = S.pen.r_pen0(1) - S.pen.tag_off(1) + (P(:, 4) - S.pen.c(1)) / 1000;
                o2 = S.pen.r_pen0(2) - S.pen.tag_off(2) + (P(:, 5) - S.pen.c(2)) / 1000;
                q1 = P(:, 1) + cs .* o1 - sn .* o2; q2 = P(:, 2) + sn .* o1 + cs .* o2;
                ln = P(:, 6) > 0.5;                                % Line_Tracking samples only
                q1(~ln) = NaN; q2(~ln) = NaN;
                set(S.fig.pen, 'XData', q2, 'YData', q1);
            catch ME
                pen_fail(sprintf('pen redraw: %s', ME.message));
            end
        end
        drawnow limitrate
    end

    function q = pen_read()
    % one sample of XY_PenCtrl/xy_pen_ctrl -> [p1_tag p2_tag psi s_cmd_X s_cmd_Y mode_line]; NaN row on failure
        q = nan(1, 6);
        try
            ro = get_param(S.pen.blk, 'RuntimeObject');
            if isempty(ro), return, end
            I = S.pen.port;
            p1 = ro.InputPort(I.p1_tag).Data; p2 = ro.InputPort(I.p2_tag).Data; ps = ro.InputPort(I.psi).Data;
            md = ro.InputPort(I.mode).Data; sc = ro.OutputPort(I.s_cmd).Data;
            if numel(md) < 3 || numel(sc) ~= 2, return, end       % no data yet (init)
            q = double([p1(1) p2(1) ps(1) sc(1) sc(2) md(3)]);
        catch ME
            pen_fail(sprintf('read %s: %s', S.pen.blk, ME.message));
        end
    end

    function pen_fail(msg)
        if S.pen.ok
            S.pen.ok = false;
            try, set(S.fig.pen, 'XData', nan, 'YData', nan); catch, end
            warning('dash_timer_v6:pen', 'Live pen path disabled for this Run: %s', msg);
        end
    end
end

function P = pen_setup(M, cfg)
% Resolve once at 'start': ports of XY_PenCtrl/xy_pen_ctrl by NAME, and r_pen0 / tag_offset / xy_stage_c (cfg.user).
% Never throws: on any problem P.ok = false and ONE warning.
    P = struct('ok', false, 'blk', [M '/XY_PenCtrl/xy_pen_ctrl'], 'port', struct(), ...
        'r_pen0', [0 0], 'tag_off', [0 0], 'c', [25.4 25.4]);
    try
        u = cfg.user;
        P.r_pen0 = double(u.r_pen0(:).'); P.tag_off = double(u.tag_offset(:).'); P.c = double(u.xy_stage_c(:).');
        nmI = get_param(find_system(P.blk, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'SearchDepth', 1, 'BlockType', 'Inport'), 'Name');
        nmO = get_param(find_system(P.blk, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'SearchDepth', 1, 'BlockType', 'Outport'), 'Name');
        pI = get_param(find_system(P.blk, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'SearchDepth', 1, 'BlockType', 'Inport'), 'Port');
        pO = get_param(find_system(P.blk, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'SearchDepth', 1, 'BlockType', 'Outport'), 'Port');
        for f = {'p1_tag', 'p2_tag', 'psi', 'mode'}
            j = strcmp(nmI, f{1}); if ~any(j), error('xy_pen_ctrl input %s not found', f{1}); end
            P.port.(f{1}) = str2double(pI{j});
        end
        j = strcmp(nmO, 's_cmd'); if ~any(j), error('xy_pen_ctrl output s_cmd not found'); end
        P.port.s_cmd = str2double(pO{j});
        P.ok = true;
    catch ME
        warning('dash_timer_v6:pen', 'Live pen path disabled for this Run: %s', ME.message);
    end
end

function F = make_figure(cfg)
% 2 x 2 layout: row 1 (both columns) wall XZ plane; row 2: V (left), omega (right). Lines are updated in place.
    old = findall(0, 'Type', 'figure', 'Tag', 'ins2v2_live'); delete(old);
    F.f = figure('Name', 'INS2v2 live (timer)', 'Tag', 'ins2v2_live', 'Color', 'w', 'NumberTitle', 'off', ...
        'Position', [60 60 900 680], 'ToolBar', 'none', 'MenuBar', 'none');
    tl = tiledlayout(F.f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    WP = cfg.user.WP;
    F.ax1 = nexttile(tl, 1, [1 2]); hold(F.ax1, 'on'); box(F.ax1, 'on'); grid(F.ax1, 'on');
    hW = plot(F.ax1, WP(:, 2), WP(:, 1), 'ks--', 'MarkerFaceColor', [1 0.85 0.3]);
    text(F.ax1, WP(:, 2), WP(:, 1), compose(' WP%d', 1:size(WP, 1)), 'FontSize', 8);
    F.traj = plot(F.ax1, nan, nan, 'b-');
    F.pen = plot(F.ax1, nan, nan, '-', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.2);
    F.now = plot(F.ax1, nan, nan, 'ro', 'MarkerFaceColor', 'r');
    set(F.ax1, 'XDir', 'reverse'); axis(F.ax1, 'equal');               % + x (left facing the wall) drawn on the left
    m = 0.3; xlim(F.ax1, [min(WP(:, 2)) - m, max(WP(:, 2)) + m]); ylim(F.ax1, [min(WP(:, 1)) - m, max(WP(:, 1)) + m]);
    xlabel(F.ax1, 'x (m)'); ylabel(F.ax1, 'z (m)');
    legend(F.ax1, [hW F.traj F.pen F.now], {'WPs / WP lines', 'robot path', 'pen (est.)', 'robot now'}, ...
        'AutoUpdate', 'off', 'Location', 'eastoutside');
    F.ax2 = nexttile(tl, 3); hold(F.ax2, 'on'); grid(F.ax2, 'on'); box(F.ax2, 'on');
    F.vc = plot(F.ax2, nan, nan, 'k-'); F.va = plot(F.ax2, nan, nan, 'b-');
    ylim(F.ax2, [-0.05 0.25]); ylabel(F.ax2, 'V (m/s)'); xlabel(F.ax2, 'sim time (s)');
    legend(F.ax2, [F.vc F.va], {'V\_cmd', 'V'}, 'AutoUpdate', 'off', 'Location', 'northwest');
    F.ax3 = nexttile(tl, 4); hold(F.ax3, 'on'); grid(F.ax3, 'on'); box(F.ax3, 'on');
    F.wc = plot(F.ax3, nan, nan, 'k-'); F.wa = plot(F.ax3, nan, nan, 'm-');
    ylim(F.ax3, [-0.6 0.6]); ylabel(F.ax3, '\Omega [-] (as before)'); xlabel(F.ax3, 'sim time (s)');
    legend(F.ax3, [F.wc F.wa], {'\Omega\_cmd', '\Omega'}, 'AutoUpdate', 'off', 'Location', 'northwest');
    for a = [F.ax1 F.ax2 F.ax3], disableDefaultInteractivity(a); a.Toolbar = []; end
    F.ttl = title(tl, 'waiting for data', 'FontSize', 10);
end

function stop_all()
    t = timerfindall('Tag', 'ins2v2_live_timer');
    if ~isempty(t), stop(t); delete(t); end
end
