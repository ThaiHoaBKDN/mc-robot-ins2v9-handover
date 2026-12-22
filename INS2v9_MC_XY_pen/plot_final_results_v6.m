function figs = plot_final_results_v6(logDir, savePng, opts)
%PLOT_FINAL_RESULTS_V6  INS2v8 post-run figures (IEEE style), rewritten 2026-12-04 (owner-approved figure set,
%   00_admin\v8_plots_ieee_20261204\PROPOSED_FIGURES.md). Previous version: backup\plot_final_results_v6_ieee_before_*.m.
%
%   figs = plot_final_results_v6(logDir)                 draws and saves logDir\plots\*.png (600 dpi) + CAPTIONS.md
%   figs = plot_final_results_v6(logDir, false)          draws only
%   figs = plot_final_results_v6(logDir, savePng, opts)  opts.stage_label = name of the stage-position source
%                                                        (default '/stage/pos'; offline tests: 'simulated stage')
%   Data: logDir\run.csv and logDir\config.json only (nothing from the base workspace, nothing written to it).
%
%   Main:        R1 ZK health (plot_zk_pf_v7)            R5 heading ZK / Xsens / reference + errors (plot_heading_v8)
%                R2 trajectory (+ zoom per Line leg)      R6 angular rate omega + error
%                R3 cross-track vs time (no XY stage)     R7 forward speed v + error
%                R4 cross-track statistics per leg        R8 commands: W, PWM, mode, wp_idx
%   Conditional: R9 position filter (use_pos_filter 1), R10 XY stage and R11 pen + centre cross-track (xy_enable 1;
%                R11 replaces R3).   Diagnostics: D1 traj law, D2 real-time pacing.
%   Style: Times New Roman 8 pt, no titles (captions in plots\CAPTIONS.md), 7.16 in wide, (a)/(b)/... labels, one
%   quantity per panel, LINE legs in the segment colours, Turning grey. Angular rate symbol: lower-case omega.
%   Positions = robot centre (tag_offset applied). Controller position = p_hat (use_pos_filter 1) or raw ZeroKey (0);
%   with use_pos_filter 1 the raw ZeroKey centre is also drawn (thin grey, reference).
if nargin < 2, savePng = true; end
if nargin < 3 || ~isstruct(opts), opts = struct(); end
if ~isfield(opts, 'stage_label'), opts.stage_label = '/stage/pos'; end
C = jsondecode(fileread(fullfile(logDir, 'config.json')));
D = readtable(fullfile(logDir, 'run.csv'), 'VariableNamingRule', 'preserve');
nmz = D.Properties.VariableNames;
has = @(c) all(ismember(cellstr(c), nmz));
t = D.time; n = numel(t);
col = @(c) getcol(D, c, n);
f0 = findall(0, 'Type', 'figure');
S = struct('fig', {}, 'file', {}, 'cap', {});          % saved figures and captions

%% ---------------- common data ----------------
md = zeros(n, 1);
md(col('mode_goto_start') > 0.5) = 1; md(col('mode_turning') > 0.5) = 2; md(col('mode_line') > 0.5) = 3; md(col('mode_stop') > 0.5) = 4;
wp = col('wp_idx'); wp(~isfinite(wp)) = 0;
psi = col('psi');
WP = reshape(double(C.user.WP), [], 2);
off = [0 0]; try, off = double(C.user.tag_offset(:).'); catch, end
use_pf = has({'p1_hat', 'p2_hat'}) && isfield(C.user, 'use_pos_filter') && double(C.user.use_pos_filter) == 1;
k_w = 0.1443; try, k_w = double(C.params.ctrl.k_w); catch, end
cs = cos(psi); sn = sin(psi);
tagc = @(a1, a2) deal(a1 - (cs * off(1) - sn * off(2)), a2 - (sn * off(1) + cs * off(2)));   % tag -> centre
[r1, r2] = tagc(col('p1'), col('p2'));                 % raw ZeroKey centre
pos_ok = col('p1') ~= 0 | col('p2') ~= 0;
if use_pf, [h1, h2] = tagc(col('p1_hat'), col('p2_hat')); else, h1 = r1; h2 = r2; end
if has({'p1_ctr', 'p2_ctr'}), c1 = col('p1_ctr'); c2 = col('p2_ctr'); else, c1 = h1; c2 = h2; end   % controller centre
r1(~pos_ok) = NaN; r2(~pos_ok) = NaN;
if has({'zk_stamp'}), st = col('zk_stamp'); zk_new = [false; diff(st) ~= 0] & st > 0; else, zk_new = true(size(r1)); end   % new ZK samples only
c1(~pos_ok) = NaN; c2(~pos_ok) = NaN;
% current segment A -> B per sample (logged WP1 / WP2 of the Chart; fallback: WP list and wp_idx)
if has({'wp1_p1', 'wp1_p2', 'wp2_p1', 'wp2_p2'})
    A1 = col('wp1_p1'); A2 = col('wp1_p2'); B1 = col('wp2_p1'); B2 = col('wp2_p2');
else
    i0 = find(pos_ok, 1); if isempty(i0), i0 = 1; end
    P = [c1(i0) c2(i0); WP]; k = min(max(wp, 1), size(WP, 1));
    A1 = P(k, 1); A2 = P(k, 2); B1 = P(k + 1, 1); B2 = P(k + 1, 2);
end
u1 = B1 - A1; u2 = B2 - A2; Lu = hypot(u1, u2); u1 = u1 ./ Lu; u2 = u2 ./ Lu;
ctf = @(p1, p2) 1e3 * (-u2 .* (p1 - A1) + u1 .* (p2 - A2));        % cross-track [mm], + = left of the segment
alf = @(p1, p2) u1 .* (p1 - A1) + u2 .* (p2 - A2);                 % distance along the segment from A [m]
is_line = md == 3 & Lu > 1e-9 & pos_ok;
ct_c = ctf(c1, c2); ct_c(~is_line) = NaN;
ct_r = ctf(r1, r2); ct_r(~is_line) = NaN;
s_c = alf(c1, c2); s_r = alf(r1, r2);
seg_ids = unique(wp(is_line)).'; seg_ids = seg_ids(seg_ids >= 1);
scol = [0 0.447 0.698; 0.835 0.369 0; 0 0.620 0.451; 0.8 0.475 0.655; 0.902 0.624 0; 0.337 0.706 0.914];
segc = @(k) scol(mod(k - 1, size(scol, 1)) + 1, :);
seglab = @(k) seg_label(k);
grey = [0.85 0.85 0.85]; c_raw = [0.62 0.55 0.85]; c_pen = [0.80 0.10 0.55];
% pen path (xy_enable 1 and stage columns): p_pen = p_tag + R(psi)*(r_pen0 - tag_offset + (stage_pos - c)/1000)
xy_en = isfield(C.user, 'xy_enable') && double(C.user.xy_enable) == 1;
has_pen = xy_en && has({'stage_pos_X', 'stage_pos_Y', 'stage_pos_age', 's_cmd_X', 's_cmd_Y'});
if has_pen
    r_pen0 = [0 0]; xyc = [25.4 25.4];
    try, r_pen0 = double(C.user.r_pen0(:).'); catch, end
    try, xyc = double(C.user.xy_stage_c(:).'); catch, end
    pen_meas = col('stage_pos_age') >= 0;
    sX = col('stage_pos_X'); sY = col('stage_pos_Y');
    sXc = col('s_cmd_X'); sYc = col('s_cmd_Y'); sX(~pen_meas) = sXc(~pen_meas); sY(~pen_meas) = sYc(~pen_meas);
    pt1 = c1 + cs * off(1) - sn * off(2); pt2 = c2 + sn * off(1) + cs * off(2);
    o1 = r_pen0(1) - off(1) + (sX - xyc(1)) / 1000; o2 = r_pen0(2) - off(2) + (sY - xyc(2)) / 1000;
    pn1 = pt1 + cs .* o1 - sn .* o2; pn2 = pt2 + sn .* o1 + cs .* o2;
    ct_p = ctf(pn1, pn2); ct_p(~is_line) = NaN; s_p = alf(pn1, pn2);
    pen_lbl = sprintf('Pen (%s)', opts.stage_label); if ~any(pen_meas), pen_lbl = 'Pen (from s_{cmd})'; end
end

%% ---------------- R1 ZK health ----------------
try
    f = plot_zk_pf_v7(D, C); set(f, 'Name', 'R1. ZK health');
    S(end + 1) = struct('fig', f, 'file', 'R1_ZK_health', 'cap', ['ZeroKey health. (a) p_1 = z and (b) p_2 = x of the ZK tag: raw new samples ' ...
        '(markers) and p_hat (line, only with use_pos_filter 1). (c) pf = 10 ins_state + us_state on the new samples; 43 = INS converged.']);
catch ME, warning('plot_v8:R1', 'R1 failed: %s', ME.message); end

%% ---------------- R2 trajectory ----------------
try
    zseg = seg_ids(seg_ids ~= 1); if isempty(zseg), zseg = seg_ids; end   % cross-track zoom tiles: Start->WP1 (leg 1) left out (owner, 2026-12-05)
    nl = max(1, numel(zseg));
    f = figure('Name', 'R2. Trajectory', 'Color', 'w');
    [~, iu, ju] = unique(round(WP * 1e4), 'rows', 'stable');
    tl = tiledlayout(f, 3, nl, 'TileSpacing', 'compact', 'Padding', 'compact');
    ax = nexttile(tl, 1, [1 nl]); hold(ax, 'on');
    H = gobjects(0);
    i0 = find(pos_ok & md > 0, 1); if isempty(i0), i0 = find(pos_ok, 1); end
    if ~isempty(i0)
        H(end + 1) = plot(ax, [c2(i0) WP(1, 2)], [c1(i0) WP(1, 1)], ':', 'Color', 'k', 'LineWidth', 0.7, 'DisplayName', 'Start \rightarrow WP1 (Goto start)');
    end
    H(end + 1) = plot(ax, WP(:, 2), WP(:, 1), '--', 'Color', 'k', 'LineWidth', 0.9, 'DisplayName', 'Reference path (WP to WP)');
    if use_pf
        m = pos_ok & md > 0 & zk_new;
        H(end + 1) = plot(ax, r2(m), r1(m), '.', 'Color', c_raw, 'MarkerSize', 3, 'DisplayName', 'Raw ZeroKey centre (samples)', 'Tag', 'raw');
    end
    m = md == 1 | md == 4; a = c2; b = c1; a(~m) = NaN; b(~m) = NaN;
    if any(m), H(end + 1) = plot(ax, a, b, '-', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.8, 'DisplayName', 'Centre, Goto start / Stop'); end
    m = md == 2; a = c2; b = c1; a(~m) = NaN; b(~m) = NaN;
    if any(m), H(end + 1) = plot(ax, a, b, '-', 'Color', [0.6 0.6 0.6], 'LineWidth', 1.2, 'DisplayName', 'Centre, Turning'); end
    for k = seg_ids
        m = is_line & wp == k; a = c2; b = c1; a(~m) = NaN; b(~m) = NaN;
        H(end + 1) = plot(ax, a, b, '-', 'Color', segc(k), 'LineWidth', 1.1, 'DisplayName', sprintf('Centre, Line %s', seglab(k))); %#ok<AGROW>
    end
    if has_pen
        a = pn2; b = pn1; a(~is_line) = NaN; b(~is_line) = NaN;
        H(end + 1) = plot(ax, a, b, '-', 'Color', c_pen, 'LineWidth', 0.8, 'DisplayName', [pen_lbl ', Line']);
    end
    % robot outlines (heading), every ~1/30 of the mission
    im = find(pos_ok & md > 0); im = im(1:max(1, round(numel(im) / 14)):end);
    for i = im'
        R = [cos(psi(i)) -sin(psi(i)); sin(psi(i)) cos(psi(i))];
        q = R * [0.15 -0.15 -0.15 0.15; 0 0.10 -0.10 0] + [c1(i); c2(i)];
        plot(ax, q(2, :), q(1, :), '-', 'Color', [0.75 0.75 0.75], 'LineWidth', 0.4, 'HandleVisibility', 'off', 'Tag', 'outline');
    end
    if ~isempty(im), H(end + 1) = plot(ax, NaN, NaN, '-', 'Color', [0.75 0.75 0.75], 'LineWidth', 0.4, 'DisplayName', 'Robot outline (heading)'); end
    if ~isempty(i0), H(end + 1) = plot(ax, c2(i0), c1(i0), 'o', 'MarkerSize', 4, 'MarkerFaceColor', 'k', 'MarkerEdgeColor', 'k', 'DisplayName', 'Start'); end
    H(end + 1) = plot(ax, WP(:, 2), WP(:, 1), 's', 'MarkerSize', 5, 'MarkerFaceColor', [0.8 0 0], 'MarkerEdgeColor', 'k', 'DisplayName', 'Waypoints');
    for i = 1:numel(iu)
        lab = strjoin(arrayfun(@(q) sprintf('WP%d', q), find(ju == i).', 'UniformOutput', false), ', ');
        text(ax, WP(iu(i), 2), WP(iu(i), 1), lab, 'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'center', 'FontSize', 8, 'Margin', 4);
    end
    set(ax, 'XDir', 'reverse'); axis(ax, 'equal');
    pa = [c1; WP(:, 1)]; pb = [c2; WP(:, 2)]; m = isfinite(pa) & isfinite(pb);
    xlim(ax, [min(pb(m)) - 0.12, max(pb(m)) + 0.12]); ylim(ax, [min(pa(m)) - 0.2, max(pa(m)) + 0.2]);
    xlabel(ax, 'p_2 = x (m), + = left'); ylabel(ax, 'p_1 = z (m), + = up');
    plabel(ax, 'a');
    % (b) vertical zoom: same x range as (a), p_1 stretched around the path (not equal axes); robot outlines and raw ZK left out
    src = setdiff(allchild(ax), [findobj(ax, 'Type', 'text', 'String', '(a)'); findall(ax, 'Tag', 'outline'); findall(ax, 'Tag', 'raw')]);
    aw = nexttile(tl, nl + 1, [1 nl]); hold(aw, 'on'); copyobj(src, aw);
    m = pos_ok & md > 0; zv = [c1(m); WP(:, 1)]; if has_pen, zv = [zv; pn1(is_line)]; end
    zv = zv(isfinite(zv)); zc = (min(zv) + max(zv)) / 2; zh = max(0.01, 0.6 * (max(zv) - min(zv)));
    set(aw, 'XDir', 'reverse'); xlim(aw, xlim(ax)); ylim(aw, zc + [-zh zh]);
    xlabel(aw, 'p_2 = x (m), + = left'); ylabel(aw, 'p_1 = z (m), zoom');
    plabel(aw, 'b');
    % zoom 2: cross-track vs distance along each Line leg
    Hz = gobjects(0);
    for j = 1:numel(zseg)
        k = zseg(j);
        az = nexttile(tl, 2 * nl + j); hold(az, 'on');
        m = is_line & wp == k;
        hz = yline(az, 0, '-', 'Color', 'k', 'LineWidth', 0.8, 'DisplayName', 'Reference path (0)');
        h5 = yline(az, [-5 5], '--', 'Color', [0.8 0 0], 'LineWidth', 0.6); set(h5(1), 'DisplayName', '\pm5 mm'); set(h5(2), 'HandleVisibility', 'off');
        h1_ = yline(az, [-1.5 1.5], ':', 'Color', [0 0.5 0], 'LineWidth', 0.8); set(h1_(1), 'DisplayName', '\pm1.5 mm'); set(h1_(2), 'HandleVisibility', 'off');
        a = s_c; a(~m) = NaN; e = ct_c; e(~m) = NaN;
        hc = plot(az, a, e, '-', 'Color', segc(k), 'LineWidth', 0.9, 'DisplayName', sprintf('Centre, Line %s', seglab(k)));
        if has_pen, a = s_p; a(~m) = NaN; e = ct_p; e(~m) = NaN; hp = plot(az, a, e, '-', 'Color', c_pen, 'LineWidth', 0.8, 'DisplayName', [pen_lbl ', Line']); end
        ylim(az, [-6 6]); yticks(az, -5:1:5);
        sl = s_c(m); if has_pen, sl = [sl; s_p(m)]; end; sl = sl(isfinite(sl));   % x range = whole leg (all samples, also those outside the +-6 mm window)
        if ~isempty(sl) && max(sl) > 0, xlim(az, [max(min(sl), -0.05), max(sl) + 0.02]); end
        text(az, 0.99, 0.985, seglab(k), 'Units', 'normalized', 'HorizontalAlignment', 'right', 'VerticalAlignment', 'top', 'FontSize', 8, 'BackgroundColor', 'w', 'Margin', 0.5);
        xlabel(az, 'Distance along the leg (m)'); if j == 1, ylabel(az, 'Cross-track (mm), + = left'); end
        plabel(az, char('b' + j));
        if j == 1
            Hz = [hz h5(1) h1_(1)];
        end
    end
    Hz = Hz(~ismember(get(Hz, 'DisplayName'), get(H, 'DisplayName')));
    lg = legend(ax, [H Hz], 'NumColumns', 3); lg.Layout.Tile = 'south';
    ieee(f, 7.16, 6.2);
    S(end + 1) = struct('fig', f, 'file', 'R2_Trajectory', 'cap', ['Trajectory on the wall plane (front view, + p_2 = left). (a) Robot centre ' ...
        '(controller position, tag_offset applied) coloured by mode / Line leg, reference path WP to WP (dashed), robot outlines, pen path on Line ' ...
        'when the XY stage was active (equal axes). (b) Same as (a) with p_1 stretched (vertical zoom, unequal axes; robot outlines and raw ZeroKey omitted). ' ...
        '(c)... Zoom per Line leg: cross-track deviation from the reference path versus distance along the leg, ' ...
        '\pm5 mm (dashed) and \pm1.5 mm (dotted) bands (Start \rightarrow WP1 not shown).']);
catch ME, warning('plot_v8:R2', 'R2 failed: %s', ME.message); end

%% ---------------- R3 / R11 cross-track vs time ----------------
try
    if has_pen
        sig = {ct_p, ct_c}; nmS = {'Pen', 'Centre'}; nm_f = 'R11. Pen and centre cross-track'; file = 'R11_Pen_and_centre_cross_track';
    else
        sig = {ct_c}; nmS = {'Centre'}; nm_f = 'R3. Cross-track'; file = 'R3_Cross_track';
    end
    f = figure('Name', nm_f, 'Color', 'w');
    tl = tiledlayout(f, 2 * numel(sig), 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    q = 0; Hl = gobjects(0);
    for p = 1:numel(sig)
        e_all = sig{p}; ym = max([10; abs(e_all(isfinite(e_all)))]); ym = 5 * ceil(1.1 * ym / 5);
        for z = 1:2
            q = q + 1; ax = nexttile(tl); hold(ax, 'on');
            if z == 1, yl = [-ym ym]; else, yl = [-6 6]; end
            Hb = background(ax, t, md, wp, seg_ids, segc, yl, true);
            hz = yline(ax, 0, '-', 'Color', 'k', 'LineWidth', 0.6, 'DisplayName', 'Reference path (0)');
            h5 = yline(ax, [-5 5], '--', 'Color', [0.8 0 0], 'LineWidth', 0.6); set(h5(1), 'DisplayName', '\pm5 mm'); set(h5(2), 'HandleVisibility', 'off');
            H = [hz h5(1)];
            if z == 2, h1_ = yline(ax, [-1.5 1.5], ':', 'Color', [0 0.5 0], 'LineWidth', 0.8); set(h1_(1), 'DisplayName', '\pm1.5 mm'); set(h1_(2), 'HandleVisibility', 'off'); H(end + 1) = h1_(1); end %#ok<AGROW>
            if z == 1 && use_pf && strcmp(nmS{p}, 'Centre'), m = zk_new & isfinite(ct_r); H(end + 1) = plot(ax, t(m), ct_r(m), '.', 'Color', c_raw, 'MarkerSize', 3, 'DisplayName', 'Raw ZeroKey centre (samples)'); end %#ok<AGROW>
            for k = seg_ids
                m = wp == k; e = e_all; e(~m) = NaN; r = sqrt(mean(e(isfinite(e)) .^ 2));
                H(end + 1) = plot(ax, t, e, '-', 'Color', segc(k), 'LineWidth', 0.8, 'DisplayName', sprintf('%s %s, RMS %.2f mm', nmS{p}, seglab(k), r)); %#ok<AGROW>
            end
            ylim(ax, yl); xlim(ax, [t(1) t(end)]);
            if z == 2, yticks(ax, -5:1:5); nclip = nnz(abs(e_all) > 6); else, nclip = 0; end
            if nclip > 0, text(ax, 0.99, 0.95, sprintf('%d samples outside', nclip), 'Units', 'normalized', 'HorizontalAlignment', 'right', 'VerticalAlignment', 'top', 'FontSize', 8, 'BackgroundColor', 'w', 'Margin', 1); end
            zs = ''; if z == 2, zs = ', zoom'; end
            ylabel(ax, sprintf('%s c.-t. (mm)%s', nmS{p}, zs));
            if q == 2 * numel(sig), xlabel(ax, 'Time (s)'); end
            plabel(ax, char('a' + q - 1));
            legend(ax, [Hb H], 'Location', 'eastoutside');
            Hl = [Hl H]; %#ok<AGROW>
        end
    end
    ieee(f, 7.16, 1.7 * 2 * numel(sig) + 0.4);
    if has_pen
        cap = ['Cross-track deviation from the reference path (WP1 \rightarrow WP2 of the current leg) on Line Tracking, + = left. ' ...
            '(a) pen, (b) pen zoom, (c) robot centre (controller position), (d) centre zoom; \pm5 mm (dashed) and \pm1.5 mm (dotted). ' ...
            sprintf('Pen position from %s.', opts.stage_label)];
    else
        cap = ['Cross-track deviation of the robot centre (controller position) from the reference path on Line Tracking, + = left. ' ...
            '(a) full range, (b) zoom with \pm5 mm (dashed) and \pm1.5 mm (dotted). Background: Line legs, Turning grey.'];
    end
    S(end + 1) = struct('fig', f, 'file', file, 'cap', cap);
catch ME, warning('plot_v8:R3', 'R3/R11 failed: %s', ME.message); end

%% ---------------- R4 cross-track statistics ----------------
try
    sigs = {ct_c}; names = {'centre'}; cols = {[0.25 0.25 0.25]};
    if use_pf, sigs{end + 1} = ct_r; names{end + 1} = 'raw centre'; cols{end + 1} = c_raw; end
    if has_pen, sigs = [{ct_p} sigs]; names = [{'pen'} names]; cols = [{c_pen} cols]; end
    T = table();
    for k = seg_ids
        for j = 1:numel(sigs)
            e = sigs{j}(wp == k); e = e(isfinite(e)); if isempty(e), continue, end
            a = sort(abs(e));
            T = [T; table(string(strrep(seglab(k), '\rightarrow', '->')), string(names{j}), numel(e), mean(e), std(e), sqrt(mean(e .^ 2)), ...
                a(end), a(max(1, ceil(0.95 * numel(a)))), 100 * mean(a <= 5), 100 * mean(a <= 1.5), ...
                'VariableNames', {'leg', 'signal', 'n', 'mean_mm', 'std_mm', 'rms_mm', 'max_abs_mm', 'p95_abs_mm', 'within_5mm_pct', 'within_1p5mm_pct'})]; %#ok<AGROW>
        end
    end
    if ~isempty(T)
        fprintf('\ncross-track per leg, Line Tracking only [mm] (+ = left of the segment):\n');
        fprintf('%-10s %-11s %6s %7s %7s %7s %7s %7s %8s %8s\n', 'leg', 'signal', 'n', 'mean', 'std', 'RMS', 'max|e|', 'p95|e|', '<=5mm %', '<=1.5mm %');
        for r = 1:height(T)
            fprintf('%-10s %-11s %6d %7.2f %7.2f %7.2f %7.2f %7.2f %8.1f %8.1f\n', T.leg(r), T.signal(r), T.n(r), T.mean_mm(r), T.std_mm(r), ...
                T.rms_mm(r), T.max_abs_mm(r), T.p95_abs_mm(r), T.within_5mm_pct(r), T.within_1p5mm_pct(r));
        end
        try, writetable(T, fullfile(logDir, 'error_stats_pen_centre.csv')); catch ME, warning('plot_v8:csv', '%s', ME.message); end
        f = figure('Name', 'R4. Cross-track statistics', 'Color', 'w');
        tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
        legs = unique(T.leg, 'stable'); lg1 = ~strcmp(legs, 'Start->WP1'); if any(lg1), legs = legs(lg1); end   % Start->WP1 not in R4 (owner, 2026-12-05); still in csv / console
        nL = numel(legs); nS = numel(names);
        q = {'mean_mm', 'rms_mm', 'within_5mm_pct'}; yl_ = {'Mean \pm std (mm)', 'RMS (mm)', 'Samples within \pm5 mm (%)'};
        for p = 1:3
            ax = nexttile(tl); hold(ax, 'on'); hb = gobjects(1, nS);
            for j = 1:nS
                xs = (1:nL) + (j - (nS + 1) / 2) * 0.8 / nS; v = nan(1, nL); sd = nan(1, nL); w1 = nan(1, nL);
                for i = 1:nL
                    r = T.leg == legs(i) & T.signal == names{j};
                    if any(r), v(i) = T.(q{p})(r); sd(i) = T.std_mm(r); w1(i) = T.within_1p5mm_pct(r); end
                end
                hb(j) = bar(ax, xs, v, 0.7 / nS, 'FaceColor', cols{j}, 'EdgeColor', 'none', 'DisplayName', names{j});
                if p == 1, errorbar(ax, xs, v, sd, 'k', 'LineStyle', 'none', 'LineWidth', 0.6, 'CapSize', 3, 'HandleVisibility', 'off'); end
                if p == 3, plot(ax, xs, w1, 'kv', 'MarkerSize', 3, 'MarkerFaceColor', 'k', 'HandleVisibility', 'off'); end
            end
            if p == 1, yline(ax, 0, 'k-', 'LineWidth', 0.5, 'HandleVisibility', 'off'); end
            if p == 3, ylim(ax, [0 115]); hb(end + 1) = plot(ax, NaN, NaN, 'kv', 'MarkerSize', 3, 'MarkerFaceColor', 'k', 'DisplayName', 'within \pm1.5 mm'); end %#ok<AGROW>
            set(ax, 'XTick', 1:nL, 'XTickLabel', strrep(legs, '->', '\rightarrow')); xlim(ax, [0.4 nL + 0.6]);
            ylabel(ax, yl_{p}); plabel(ax, char('a' + p - 1));
            if p == 3, lg = legend(ax, hb, 'NumColumns', nS + 1); lg.Layout.Tile = 'north'; end
        end
        ieee(f, 7.16, 2.8); set(findall(f, 'Type', 'axes'), 'XTickLabelRotation', 0);   % labels fit at 7.16 in; auto-rotation clipped them
        S(end + 1) = struct('fig', f, 'file', 'R4_Cross_track_statistics', 'cap', ['Cross-track statistics per Line leg (Line Tracking samples; Start \rightarrow WP1 omitted, see the csv): ' ...
            '(a) mean \pm std, (b) RMS, (c) share of samples within \pm5 mm (bars) and \pm1.5 mm (triangles). Numbers: error_stats_pen_centre.csv.']);
    end
catch ME, warning('plot_v8:R4', 'R4 failed: %s', ME.message); end

%% ---------------- R5 heading ----------------
try
    f = plot_heading_v8(D, C); set(f, 'Name', 'R5. Heading');
    S(end + 1) = struct('fig', f, 'file', 'R5_Heading', 'cap', ['Heading. (a) ZeroKey heading \psi (controller), Xsens heading (aligned to ZK at ARM, ' ...
        'reference only) and reference (\psi_d on Line Tracking incl. crab_ff, target heading in Turning). (b) Error = reference - heading, ' ...
        'full range (clipped at \pm20 deg). (c) Error zoom on Line Tracking. (d) ZK - Xsens with the \pm5 deg warning threshold.']);
catch ME, warning('plot_v8:R5', 'R5 failed: %s', ME.message); end

%% ---------------- R6 angular rate omega ----------------
try
    w_c = col('w_cmd') / k_w; w_z = col('rate_ctrl'); w_x = col('imu_gz');
    f = figure('Name', 'R6. Angular rate', 'Color', 'w');
    tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    ax = nexttile(tl); hold(ax, 'on'); v = [w_c; w_z]; yl = padlim(v);
    Hb = background(ax, t, md, wp, seg_ids, segc, yl, false);
    H = [plot(ax, t, w_x, '-', 'Color', [0.85 0.33 0.10], 'LineWidth', 0.5, 'DisplayName', '\omega Xsens (reference)'), ...
         plot(ax, t, w_z, '-', 'Color', [0.38 0.31 0.84], 'LineWidth', 0.7, 'DisplayName', '\omega ZeroKey (controller)'), ...
         plot(ax, t, w_c, '-', 'Color', 'k', 'LineWidth', 0.8, 'DisplayName', '\omega_{cmd}')];
    ylim(ax, yl); xlim(ax, [t(1) t(end)]); ylabel(ax, '\omega (rad/s)'); plabel(ax, 'a');
    legend(ax, [Hb H], 'Location', 'eastoutside');
    ax = nexttile(tl); hold(ax, 'on'); e = w_c - w_z; yl = padlim(e);
    Hb = background(ax, t, md, wp, seg_ids, segc, yl, false);
    H = [plot(ax, t, e, '-', 'Color', [0.38 0.31 0.84], 'LineWidth', 0.6, 'DisplayName', '\omega_{cmd} - \omega ZeroKey'), yline(ax, 0, 'k-', 'LineWidth', 0.5, 'DisplayName', '0')];
    ylim(ax, yl); xlim(ax, [t(1) t(end)]); ylabel(ax, '\omega error (rad/s)'); xlabel(ax, 'Time (s)'); plabel(ax, 'b');
    legend(ax, [Hb H], 'Location', 'eastoutside');
    ieee(f, 7.16, 3.6);
    S(end + 1) = struct('fig', f, 'file', 'R6_Angular_rate', 'cap', sprintf(['Angular rate \\omega (lower-case omega). (a) Command \\omega_{cmd} ' ...
        '(= logged w_cmd / k_w, k_w = %.4f), ZeroKey heading rate used by the controller (rate_ctrl) and Xsens gyro z (reference). ' ...
        '(b) Error \\omega_{cmd} - \\omega ZeroKey.'], k_w));
catch ME, warning('plot_v8:R6', 'R6 failed: %s', ME.message); end

%% ---------------- R7 forward speed ----------------
try
    vc = col('v_cmd'); va = col('v_act');
    f = figure('Name', 'R7. Forward speed', 'Color', 'w');
    tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    ax = nexttile(tl); hold(ax, 'on'); yl = padlim([vc; va]);
    Hb = background(ax, t, md, wp, seg_ids, segc, yl, false);
    H = [plot(ax, t, va, '-', 'Color', [0.38 0.31 0.84], 'LineWidth', 0.7, 'DisplayName', 'v measured (ZeroKey, body forward)'), ...
         plot(ax, t, vc, '-', 'Color', 'k', 'LineWidth', 0.8, 'DisplayName', 'v_{cmd}')];
    ylim(ax, yl); xlim(ax, [t(1) t(end)]); ylabel(ax, 'v (m/s)'); plabel(ax, 'a'); legend(ax, [Hb H], 'Location', 'eastoutside');
    ax = nexttile(tl); hold(ax, 'on'); e = vc - va; yl = padlim(e);
    Hb = background(ax, t, md, wp, seg_ids, segc, yl, false);
    H = [plot(ax, t, e, '-', 'Color', [0.38 0.31 0.84], 'LineWidth', 0.6, 'DisplayName', 'v_{cmd} - v'), yline(ax, 0, 'k-', 'LineWidth', 0.5, 'DisplayName', '0')];
    ylim(ax, yl); xlim(ax, [t(1) t(end)]); ylabel(ax, 'v error (m/s)'); xlabel(ax, 'Time (s)'); plabel(ax, 'b'); legend(ax, [Hb H], 'Location', 'eastoutside');
    ieee(f, 7.16, 3.6);
    S(end + 1) = struct('fig', f, 'file', 'R7_Forward_speed', 'cap', '(a) Forward speed command v_{cmd} and measured body forward speed v. (b) Error v_{cmd} - v.');
catch ME, warning('plot_v8:R7', 'R7 failed: %s', ME.message); end

%% ---------------- R8 commands ----------------
try
    f = figure('Name', 'R8. Commands', 'Color', 'w');
    tl = tiledlayout(f, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    ax = nexttile(tl); hold(ax, 'on'); W = col('tc_W'); yl = padlim(W);
    Hb = background(ax, t, md, wp, seg_ids, segc, yl, false);
    H = plot(ax, t, W, 'k-', 'LineWidth', 0.6, 'DisplayName', 'W (turn\_ctrl output)');
    ylim(ax, yl); xlim(ax, [t(1) t(end)]); ylabel(ax, 'Steering W (-)'); plabel(ax, 'a'); legend(ax, [Hb H], 'Location', 'eastoutside');
    ax = nexttile(tl); hold(ax, 'on'); pl = col('pwm_sent_left'); pr = col('pwm_sent_right'); yl = padlim([pl; pr; 1500]);
    Hb = background(ax, t, md, wp, seg_ids, segc, yl, false);
    H = [plot(ax, t, pl, '-', 'Color', [0 0.447 0.698], 'LineWidth', 0.6, 'DisplayName', 'left'), ...
         plot(ax, t, pr, '-', 'Color', [0.835 0.369 0], 'LineWidth', 0.6, 'DisplayName', 'right'), ...
         yline(ax, 1500, ':', 'Color', [0.3 0.3 0.3], 'DisplayName', 'neutral 1500 \mus')];
    ylim(ax, yl); xlim(ax, [t(1) t(end)]); ylabel(ax, 'PWM sent (\mus)'); plabel(ax, 'b'); legend(ax, [Hb H], 'Location', 'eastoutside');
    ax = nexttile(tl); hold(ax, 'on');
    H = stairs(ax, t, md, 'k-', 'LineWidth', 0.7, 'DisplayName', 'mode');
    set(ax, 'YTick', 0:4, 'YTickLabel', {'wait', 'Goto', 'Turning', 'Line', 'Stop'}); ylim(ax, [-0.3 4.3]); xlim(ax, [t(1) t(end)]);
    ylabel(ax, 'Mode'); plabel(ax, 'c'); legend(ax, H, 'Location', 'eastoutside');
    ax = nexttile(tl); hold(ax, 'on');
    H = stairs(ax, t, wp, 'k-', 'LineWidth', 0.7, 'DisplayName', 'wp\_idx (target WP)');
    ylim(ax, [-0.3 max(wp) + 0.3]); yticks(ax, 0:max(wp)); xlim(ax, [t(1) t(end)]);
    ylabel(ax, 'Target WP'); xlabel(ax, 'Time (s)'); plabel(ax, 'd'); legend(ax, H, 'Location', 'eastoutside');
    ieee(f, 7.16, 5.4);
    S(end + 1) = struct('fig', f, 'file', 'R8_Commands', 'cap', ['Commands to the tracks. (a) Steering W into calc_pwm_v2, (b) PWM sent to /motor_pwm ' ...
        '(after pwm_hold), (c) mission mode, (d) target waypoint index.']);
catch ME, warning('plot_v8:R8', 'R8 failed: %s', ME.message); end

%% ---------------- R9 position filter ----------------
if use_pf && has({'pf_innov', 'pf_reject'})
    try
        gate = 0.15; try, gate = C.params.pf.gate; catch, end
        inn = col('pf_innov'); rej = col('pf_reject') > 0.5;
        f = figure('Name', 'R9. Position filter', 'Color', 'w');
        tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
        ax = nexttile(tl); hold(ax, 'on');
        H = [plot(ax, t, 1e3 * inn, '-', 'Color', [0.38 0.31 0.84], 'LineWidth', 0.6, 'DisplayName', '|innovation|'), ...
             plot(ax, t(rej), 1e3 * inn(rej), '.', 'Color', [0.85 0.33 0.10], 'MarkerSize', 5, 'DisplayName', 'rejected'), ...
             yline(ax, 1e3 * gate, '--', 'Color', [0.3 0.3 0.3], 'DisplayName', sprintf('gate %.0f mm', 1e3 * gate))];
        xlim(ax, [t(1) t(end)]); ylabel(ax, '|innovation| (mm)'); plabel(ax, 'a'); legend(ax, H, 'Location', 'eastoutside');
        ax = nexttile(tl); hold(ax, 'on');
        H = plot(ax, t, 1e3 * hypot(h1 - r1, h2 - r2), '-', 'Color', [0.3 0.3 0.3], 'LineWidth', 0.6, 'DisplayName', '|p\_hat - raw|');
        xlim(ax, [t(1) t(end)]); ylabel(ax, '|p\_hat - raw| (mm)'); xlabel(ax, 'Time (s)'); plabel(ax, 'b'); legend(ax, H, 'Location', 'eastoutside');
        ieee(f, 7.16, 3.6);
        S(end + 1) = struct('fig', f, 'file', 'R9_Position_filter', 'cap', '(a) Position-filter innovation, rejected samples and gate. (b) Distance between p_hat and the raw ZeroKey position.');
        fprintf('Position filter over the run: reject %.1f %%, max innovation %.0f mm\n', 100 * mean(rej), 1e3 * max(inn));
    catch ME, warning('plot_v8:R9', 'R9 failed: %s', ME.message); end
end

%% ---------------- R10 XY stage ----------------
if has_pen && has({'s_star_X', 's_star_Y'})
    try
        lim = [0.5 50.3]; try, lim = double(C.user.xy_lim(:).'); catch, end
        seen = col('stage_pos_age') >= 0;
        f = figure('Name', 'R10. XY stage', 'Color', 'w');
        tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact'); axn = {'X', 'Y'}; axd = {'forward', 'left'};
        for p = 1:2
            ax = nexttile(tl); hold(ax, 'on'); yl = [-5 56];
            Hb = background(ax, t, md, wp, seg_ids, segc, yl, false);
            sp = col(['stage_pos_' axn{p}]); sp(~seen) = NaN;
            h4 = yline(ax, [0 50.8], '-', 'Color', [0.3 0.3 0.3], 'LineWidth', 0.6); set(h4(1), 'DisplayName', 'travel 0 / 50.8 mm'); set(h4(2), 'HandleVisibility', 'off');
            h5 = yline(ax, lim, '--', 'Color', [0.8 0 0], 'LineWidth', 0.6); set(h5(1), 'DisplayName', sprintf('clamp [%.1f %.1f] mm', lim)); set(h5(2), 'HandleVisibility', 'off');
            H = [plot(ax, t, col(['s_star_' axn{p}]), ':', 'Color', [0 0.45 0.70], 'LineWidth', 0.8, 'DisplayName', 's^{*} (target)'), ...
                 plot(ax, t, col(['s_cmd_' axn{p}]), '-', 'Color', [0.84 0.37 0], 'LineWidth', 0.7, 'DisplayName', 's_{cmd} (command)'), ...
                 plot(ax, t, sp, '-', 'Color', [0 0.62 0.45], 'LineWidth', 0.7, 'DisplayName', sprintf('stage position (%s)', opts.stage_label)), h4(1), h5(1)];
            ylim(ax, yl); xlim(ax, [t(1) t(end)]); ylabel(ax, sprintf('Stage %s, %s (mm)', axn{p}, axd{p})); plabel(ax, char('a' + p - 1));
            if p == 2, xlabel(ax, 'Time (s)'); end
            legend(ax, [Hb H], 'Location', 'eastoutside');
        end
        ieee(f, 7.16, 3.6);
        S(end + 1) = struct('fig', f, 'file', 'R10_XY_stage', 'cap', ['XY stage, (a) X = robot forward, (b) Y = robot left: target s^{*} before clamp, ' ...
            'command s_{cmd} (clamp and rate limit), measured stage position, travel limits and clamp.']);
    catch ME, warning('plot_v8:R10', 'R10 failed: %s', ME.message); end
end

%% ---------------- D1 traj law ----------------
if has({'traj_lead', 'traj_ex', 'traj_ey', 'traj_eth', 'traj_v_cmd', 'traj_omega_cmd'})
    try
        nlm = double(md == 3); nlm(md ~= 3) = NaN;
        f = figure('Name', 'D1. Traj law', 'Color', 'w');
        tl = tiledlayout(f, 5, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
        Q = {{1e3 * col('traj_lead'), 'rabbit lead', 1e3 * col('traj_ex'), 'e_x (body)'}, 'Along (mm)'
             {1e3 * col('traj_ey'), 'e_y (to rabbit)'}, 'Lateral e_y (mm)'
             {rad2deg(col('traj_eth')), 'e_\theta'}, 'e_\theta (deg)'
             {col('traj_v_cmd'), 'law v'}, 'v (m/s)'
             {col('traj_omega_cmd'), 'law \omega'}, '\omega (rad/s)'};
        lc = {[0 0 0], [0 0.447 0.698]};
        for p = 1:5
            ax = nexttile(tl); hold(ax, 'on'); qq = Q{p, 1}; H = gobjects(0);
            for j = 1:2:numel(qq), H(end + 1) = plot(ax, t, qq{j} .* nlm, '-', 'Color', lc{(j + 1) / 2}, 'LineWidth', 0.6, 'DisplayName', qq{j + 1}); end %#ok<AGROW>
            xlim(ax, [t(1) t(end)]); ylabel(ax, Q{p, 2}); plabel(ax, char('a' + p - 1)); legend(ax, H, 'Location', 'eastoutside');
            if p == 5, xlabel(ax, 'Time (s)'); end
        end
        ieee(f, 7.16, 6.0);
        S(end + 1) = struct('fig', f, 'file', 'diag_D1_Traj_law', 'cap', ['Line guidance ''traj'' (Line Tracking only): (a) rabbit lead and e_x, (b) e_y, ' ...
            '(c) e_\theta, (d) law output v, (e) law output \omega (before the saturations).']);
    catch ME, warning('plot_v8:D1', 'D1 failed: %s', ME.message); end
end

%% ---------------- D2 pacing ----------------
if has({'pace_r'})
    try
        pr = col('pace_r'); pr(pr < 0) = NaN;
        f = figure('Name', 'D2. Pacing', 'Color', 'w'); ax = axes(f); hold(ax, 'on');
        H = plot(ax, t, pr, 'k-', 'LineWidth', 0.6, 'DisplayName', 'model time / wall time');
        try
            H(end + 1) = yline(ax, C.params.pace.R_WARN, '--', 'Color', [0.95 0.6 0.1], 'DisplayName', sprintf('warn %.2f', C.params.pace.R_WARN));
            H(end + 1) = yline(ax, C.params.pace.R_STOP, '--', 'Color', [0.8 0 0], 'DisplayName', sprintf('stop %.2f', C.params.pace.R_STOP));
        catch, end
        xlim(ax, [t(1) t(end)]); ylabel(ax, 'Pacing ratio (-)'); xlabel(ax, 'Time (s)'); legend(ax, H, 'Location', 'eastoutside');
        ieee(f, 7.16, 2.0);
        S(end + 1) = struct('fig', f, 'file', 'diag_D2_Pacing', 'cap', 'Real-time pacing: simulation time / wall-clock time with the warning and stop thresholds.');
    catch ME, warning('plot_v8:D2', 'D2 failed: %s', ME.message); end
end

%% ---------------- save ----------------
figs = setdiff(findall(0, 'Type', 'figure'), f0);
if savePng
    pd = fullfile(logDir, 'plots'); if ~isfolder(pd), mkdir(pd); end
    fid = fopen(fullfile(pd, 'CAPTIONS.md'), 'w', 'n', 'UTF-8');
    fprintf(fid, '# Figure captions, run %s\n\nGenerated by plot_final_results_v6.m (INS2v8). use_pos_filter %d, xy_enable %d.\n\n', ...
        char(string(regexprep(logDir, '.*[\\/]', ''))), use_pf, xy_en);
    for k = 1:numel(S)
        try, exportgraphics(S(k).fig, fullfile(pd, [S(k).file '.png']), 'Resolution', 600); catch ME, warning('plot_v8:png', '%s: %s', S(k).file, ME.message); end
        fprintf(fid, '- **%s.png**: %s\n', S(k).file, strrep(strrep(S(k).cap, '\', ''), '_{', '_'));
    end
    fclose(fid);
    fprintf('[plot] %d figures -> %s (600 dpi, CAPTIONS.md)\n', numel(S), pd);
end
end

%% ===================== local functions =====================
function v = getcol(D, c, n)
    if ismember(c, D.Properties.VariableNames), v = double(D.(c)); else, v = nan(n, 1); end
end

function s = seg_label(k)
    if k == 1, s = 'Start\rightarrowWP1'; else, s = sprintf('WP%d\\rightarrowWP%d', k - 1, k); end
end

function yl = padlim(v)
    v = v(isfinite(v));
    if isempty(v), yl = [-1 1]; return, end
    p = 0.08 * max(eps + max(v) - min(v), 1e-3); yl = [min(v) - p, max(v) + p];
end

function plabel(ax, ch)
    text(ax, 0.005, 0.95, sprintf('(%s)', ch), 'Units', 'normalized', 'VerticalAlignment', 'top', 'FontSize', 8, 'BackgroundColor', 'w', 'Margin', 0.5);
end

function h = background(ax, t, md, wp, seg_ids, segc, yl, lineOnlyLegend)
% LINE legs in the segment colours (alpha 0.12) and Turning grey; one legend entry each
    h = gobjects(0);
    for k = seg_ids
        [s, e] = runs(md == 3 & wp == k); if isempty(s), continue, end
        if k == 1, nm = 'LINE Start\rightarrowWP1'; else, nm = sprintf('LINE WP%d\\rightarrowWP%d', k - 1, k); end
        for r = 1:numel(s)
            p = patch(ax, t([s(r) e(r) e(r) s(r)]), yl([1 1 2 2]), segc(k), 'FaceAlpha', 0.12, 'EdgeColor', 'none', 'DisplayName', nm);
            if r == 1 && ~lineOnlyLegend, h(end + 1) = p; else, p.HandleVisibility = 'off'; end %#ok<AGROW>
        end
    end
    [s, e] = runs(md == 2);
    for r = 1:numel(s)
        p = patch(ax, t([s(r) e(r) e(r) s(r)]), yl([1 1 2 2]), [0.85 0.85 0.85], 'EdgeColor', 'none', 'DisplayName', 'Turning');
        if r == 1, h(end + 1) = p; else, p.HandleVisibility = 'off'; end %#ok<AGROW>
    end
end

function [s, e] = runs(m)
    d = diff([0; m(:); 0]); s = find(d == 1); e = find(d == -1) - 1;
end

function ieee(fig, w, h)
% IEEE style (00_admin\figs_ins0_ok_runs_20261119\ieee_fig_style.m): Times New Roman 8 pt, no titles, light grid
    fnt = 'Times New Roman';
    set(fig, 'Color', 'w', 'Units', 'inches', 'Position', [0.5 0.5 w h]);
    for a = findall(fig, 'Type', 'axes')'
        set(a, 'FontName', fnt, 'FontSize', 8, 'Box', 'on', 'XGrid', 'on', 'YGrid', 'on', 'GridAlpha', 0.15, 'LineWidth', 0.5, 'Layer', 'top');
        title(a, '');
    end
    set(findall(fig, 'Type', 'legend'), 'FontName', fnt, 'FontSize', 8, 'Box', 'off');
    set(findall(fig, 'Type', 'text'), 'FontName', fnt);
end
