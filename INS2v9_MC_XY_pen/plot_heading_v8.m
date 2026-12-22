function fig = plot_heading_v8(D, C)
%PLOT_HEADING_V8  INS2v8 figure 15 'Heading ZK, Xsens and reference' (2026-12-04). Post-run plot only.
%   fig = plot_heading_v8(D, C)   D = run.csv table (readtable, VariableNamingRule preserve), C = config.json struct.
%   Called by plot_final_results_v6 (Exp\7 copy), saved as plots\15_Heading_ZK_Xsens_and_reference.png (600 dpi).
%   Panels, shared model time axis (after the first ZK heading sample with zk_hdg_ok = 1):
%     (a) heading [deg]: ZK = controller heading psi (ZK body-z, zk_abs init); Xsens = Xsens psi0 heading aligned to the
%         ZK heading at ARM (= psi - hdg_diff, block heading_src, reference only); reference = psi_d on Line Tracking
%         (traj law, incl. crab_ff) and psi + th_err_turning (target heading of the turn) in Turning; NaN elsewhere.
%     (b) heading error = reference - heading [deg] for ZK and Xsens (where the reference exists; = th_err_turning in Turning).
%     (c) error zoom on Line Tracking (+-5 deg window, Line samples only).
%     (d) ZK - Xsens [deg] = hdg_diff, with the warning threshold cmp_deg (+-5 deg, zk_only).
%   Headings are unwrapped on the ZK heading; Xsens and reference are drawn on the same branch (no 360 deg jumps).
%   Background: LINE segments in the figure-8 colours, Turning grey (as figures 12-14).
names = D.Properties.VariableNames; has = @(c) all(ismember(c, names));
need = {'psi', 'hdg_diff', 'zk_hdg_ok'};
fig = figure('Name', '15. Heading ZK Xsens and reference', 'Color', 'w');
if ~has(need)
    text(axes(fig), 0.5, 0.5, sprintf('columns missing: %s', strjoin(setdiff(need, names), ', ')), 'HorizontalAlignment', 'center');
    return
end
t = D.time; n = numel(t);
md = zeros(n, 1);
if has({'mode_goto_start', 'mode_turning', 'mode_line', 'mode_stop'})
    md(D.mode_goto_start > 0.5) = 1; md(D.mode_turning > 0.5) = 2; md(D.mode_line > 0.5) = 3; md(D.mode_stop > 0.5) = 4;
end
wp = zeros(n, 1); if has({'wp_idx'}), wp = D.wp_idx; end
ok = D.zk_hdg_ok > 0.5;
i0 = find(ok, 1); if isempty(i0), i0 = 1; end
act = false(n, 1); act(i0:end) = true; act = act & ok;
wr = @(a) atan2(sin(a), cos(a));
psi_zk = unwrap(D.psi);
psi_xs = psi_zk + wr(-D.hdg_diff * pi / 180);                        % = psi - hdg_diff, on the ZK branch
ref = nan(n, 1);
if has({'psi_d'}), m = md == 3; ref(m) = psi_zk(m) + wr(D.psi_d(m) - D.psi(m)); end
if has({'th_err_turning'}), m = md == 2; ref(m) = psi_zk(m) + D.th_err_turning(m); end
e_zk = (ref - psi_zk) * 180 / pi; e_xs = (ref - psi_xs) * 180 / pi;   % same branch: no wrap (a cw 180 deg turn starts at -180)
d_zx = D.hdg_diff;
cmp = 5; try, cmp = C.params.src.cmp_deg; catch, end
psi_zk(~act) = NaN; psi_xs(~act) = NaN; ref(~act) = NaN; e_zk(~act) = NaN; e_xs(~act) = NaN; d_zx(~act) = NaN;
WP = zeros(0, 2); try, WP = reshape(double(C.user.WP), [], 2); catch, end
is_line = md == 3; seg_ids = unique(wp(is_line)).'; seg_ids = seg_ids(isfinite(seg_ids) & seg_ids >= 1);
scol = [0 0.447 0.698; 0.835 0.369 0; 0 0.620 0.451; 0.8 0.475 0.655; 0.902 0.624 0; 0.337 0.706 0.914];   % = R2/R3/R11 segment colours
nC = max([size(WP, 1), seg_ids, 1]); cmap = scol(mod((1:nC) - 1, size(scol, 1)) + 1, :);
col_zk = [0.38 0.31 0.84]; col_xs = [0.85 0.33 0.10]; col_ref = [0 0 0];
fnt = 'Times New Roman';
tl = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ez_zk = e_zk; ez_xs = e_xs; ez_zk(~is_line) = NaN; ez_xs(~is_line) = NaN;
for k = 1:4
    ax = nexttile(tl); hold(ax, 'on'); box(ax, 'on'); grid(ax, 'on');
    switch k
        case 1, v = [psi_zk; psi_xs; ref] * 180 / pi;
        case 2, v = [e_zk; e_xs];
        case 3, v = [-5; 5];
        case 4, v = [d_zx; cmp; -cmp];
    end
    v = v(isfinite(v));
    if isempty(v), yl = [-1 1]; else, pad = 0.08 * max(1, max(v) - min(v)); yl = [min(v) - pad, max(v) + pad]; end
    if k == 2, yl = max(min(yl, 20), -20); end
    if k == 3, yl = [-5 5]; end                       % errors: +-20 deg at most (turn start = large error)
    h = background(ax, t, md, wp, seg_ids, cmap, yl);
    switch k
        case 1
            h(end + 1) = plot(ax, t, ref * 180 / pi, '--', 'Color', col_ref, 'LineWidth', 0.9, 'DisplayName', 'Reference (\psi_d Line, target Turning)');
            h(end + 1) = plot(ax, t, psi_xs * 180 / pi, '-', 'Color', col_xs, 'LineWidth', 0.8, 'DisplayName', 'Xsens (aligned at ARM, reference only)');
            h(end + 1) = plot(ax, t, psi_zk * 180 / pi, '-', 'Color', col_zk, 'LineWidth', 0.9, 'DisplayName', 'ZeroKey \psi (controller)');
            ylabel(ax, 'Heading (deg)');
        case 2
            h(end + 1) = plot(ax, t, e_xs, '-', 'Color', col_xs, 'LineWidth', 0.8, 'DisplayName', 'Xsens error = ref - \psi_{xs}');
            h(end + 1) = plot(ax, t, e_zk, '-', 'Color', col_zk, 'LineWidth', 0.9, 'DisplayName', 'ZeroKey error = ref - \psi');
            h(end + 1) = yline(ax, 0, '-', 'Color', [0.4 0.4 0.4], 'LineWidth', 0.5, 'DisplayName', '0');
            nclip = nnz(abs([e_zk; e_xs]) > 20);
            if nclip > 0, text(ax, 0.995, 0.95, sprintf('%d samples outside \\pm20 deg (turn start)', nclip), 'Units', 'normalized', ...
                    'HorizontalAlignment', 'right', 'VerticalAlignment', 'top', 'FontSize', 8, 'BackgroundColor', 'w'); end
            ylabel(ax, 'Heading error (deg)');
        case 3
            h(end + 1) = plot(ax, t, ez_xs, '-', 'Color', col_xs, 'LineWidth', 0.8, 'DisplayName', 'Xsens error, Line');
            h(end + 1) = plot(ax, t, ez_zk, '-', 'Color', col_zk, 'LineWidth', 0.9, 'DisplayName', 'ZeroKey error, Line');
            h(end + 1) = yline(ax, 0, '-', 'Color', [0.4 0.4 0.4], 'LineWidth', 0.5, 'DisplayName', '0');
            nclip = nnz(abs([ez_zk; ez_xs]) > 5);
            if nclip > 0, text(ax, 0.995, 0.95, sprintf('%d Line samples outside \\pm5 deg', nclip), 'Units', 'normalized', ...
                    'HorizontalAlignment', 'right', 'VerticalAlignment', 'top', 'FontSize', 8, 'BackgroundColor', 'w'); end
            ylabel(ax, 'Error, Line zoom (deg)');
        case 4
            h(end + 1) = plot(ax, t, d_zx, '-', 'Color', [0.2 0.2 0.2], 'LineWidth', 0.8, 'DisplayName', 'ZeroKey - Xsens (hdg\_diff)');
            h(end + 1) = yline(ax, cmp, ':', 'Color', [0.8 0 0], 'LineWidth', 0.8, 'DisplayName', sprintf('\\pm%g deg warning', cmp));
            yline(ax, -cmp, ':', 'Color', [0.8 0 0], 'LineWidth', 0.8, 'HandleVisibility', 'off');
            ylabel(ax, 'ZK - Xsens (deg)'); xlabel(ax, 'Time (s)');
    end
    ylim(ax, yl); xlim(ax, [t(1) t(end)]);
    text(ax, 0.005, 0.95, sprintf('(%s)', char('a' + k - 1)), 'Units', 'normalized', 'VerticalAlignment', 'top', 'FontSize', 8);
    legend(ax, h, 'Location', 'eastoutside', 'FontName', fnt, 'FontSize', 8, 'Box', 'off');
    set(ax, 'FontName', fnt, 'FontSize', 8, 'GridAlpha', 0.15, 'LineWidth', 0.5, 'Layer', 'top');
end
set(fig, 'Units', 'inches', 'Position', [0.7 0.7 7.16 6.2]);
set(findall(fig, 'Type', 'text'), 'FontName', fnt);
% summary (Command Window): Line Tracking RMS heading error per leg
if has({'psi_d'})
    fprintf('\nheading error on Line Tracking (ref - heading) [deg]:\n%-12s %8s %8s %8s\n', 'leg', 'ZK RMS', 'XS RMS', 'ZK-XS');
    for k = seg_ids
        m = is_line & wp == k & act;
        if ~any(m), continue, end
        if k == 1, lg = 'Start->WP1'; else, lg = sprintf('WP%d->WP%d', k - 1, k); end
        fprintf('%-12s %8.2f %8.2f %8.2f\n', lg, sqrt(mean(e_zk(m) .^ 2, 'omitnan')), sqrt(mean(e_xs(m) .^ 2, 'omitnan')), mean(d_zx(m), 'omitnan'));
    end
end
end

function h = background(ax, t, md, wp, seg_ids, cmap, yl)
% LINE segments (figure-8 colours, alpha 0.12), Turning (grey); one legend entry each
h = gobjects(0);
for k = seg_ids
    [s, e] = runs(md == 3 & wp == k); if isempty(s), continue, end
    if k == 1, nm = 'LINE Start\rightarrowWP1'; else, nm = sprintf('LINE WP%d\\rightarrowWP%d', k - 1, k); end
    for r = 1:numel(s)
        p = patch(ax, t([s(r) e(r) e(r) s(r)]), yl([1 1 2 2]), cmap(k, :), 'FaceAlpha', 0.12, 'EdgeColor', 'none', 'DisplayName', nm);
        if r == 1, h(end + 1) = p; else, p.HandleVisibility = 'off'; end %#ok<AGROW>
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
