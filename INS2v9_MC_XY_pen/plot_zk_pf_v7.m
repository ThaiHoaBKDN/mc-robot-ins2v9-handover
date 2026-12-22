function fig = plot_zk_pf_v7(D, C)
%PLOT_ZK_PF_V7  INS2v7_XY figure 14 'ZK position and pf vs time' (2026-12-02). Post-run plot only.
%   fig = plot_zk_pf_v7(D, C)   D = run.csv table (readtable, VariableNamingRule preserve), C = config.json struct.
%   Called by plot_final_results_v6 (Exp\6 copy), which saves it as plots\14_ZK_position_and_pf_vs_time.png (600 dpi).
%   3 panels, shared model time axis:
%     (a) p1 = z (height) and (b) p2 = x (horizontal): raw ZeroKey TAG position (p1_raw/p2_raw, markers, NEW samples
%         only = rows where zk_stamp changes) and p_hat (p1_hat/p2_hat, filtered tag position, line);
%     (c) zk_pf (10*ins_state + us_state) as stairs on the new samples, pf ~= 43 samples in a warning colour,
%         dashed line at 43, summary box.
%   Background: LINE segments in the WP-segment colours of figure 8, Turning light grey, light red band where
%   pf ~= 43 for > 0.5 s; WP switches as thin vertical lines. Missing columns: the panel says so instead of failing.
names = D.Properties.VariableNames; has = @(c) all(ismember(c, names));
t = D.time; n = numel(t);
md = zeros(n, 1);
if has({'mode_goto_start', 'mode_turning', 'mode_line', 'mode_stop'})
    md(D.mode_goto_start > 0.5) = 1; md(D.mode_turning > 0.5) = 2; md(D.mode_line > 0.5) = 3; md(D.mode_stop > 0.5) = 4;
end
wp = zeros(n, 1); if has({'wp_idx'}), wp = D.wp_idx; end
stamp = []; if has({'zk_stamp'}), stamp = D.zk_stamp; end
if isempty(stamp), new = true(n, 1); else, new = [false; diff(stamp) ~= 0] & stamp > 0; end
if has({'p1_raw', 'p2_raw'}), raw = {D.p1_raw, D.p2_raw}; rlab = 'Raw ZeroKey tag (new samples)';
elseif has({'p1', 'p2'}), raw = {D.p1, D.p2}; rlab = 'Raw ZeroKey (new samples)';
else, raw = {}; end
if has({'p1_hat', 'p2_hat'}), hat = {D.p1_hat, D.p2_hat}; else, hat = {}; end
% INS2v8 (2026-12-04, owner): p_hat only when the run used the position filter (config.json use_pos_filter = 1)
try, if double(C.user.use_pos_filter) ~= 1, hat = {}; end, catch, end
pf = []; if has({'zk_pf'}), pf = D.zk_pf; end
S = zk_pf_stats_v7(t, pf, stamp, md);
WP = zeros(0, 2); try, WP = reshape(double(C.user.WP), [], 2); catch, end
% colours: LINE segments as figure 8 (v8 segment palette indexed by wp_idx), Turning grey as figures 12/13
is_line = md == 3; seg_ids = unique(wp(is_line)).'; seg_ids = seg_ids(isfinite(seg_ids) & seg_ids >= 1);
scol = [0 0.447 0.698; 0.835 0.369 0; 0 0.620 0.451; 0.8 0.475 0.655; 0.902 0.624 0; 0.337 0.706 0.914];   % = R2..R11 segment colours
nC = max([size(WP, 1), seg_ids, 1]); cmap = scol(mod((1:nC) - 1, size(scol, 1)) + 1, :);
col_raw = [0.62 0.55 0.85];   % light purple dots = raw ZK (same as R2/R3/R11); dark purple line = p_hat
col_hat = [0.38 0.31 0.84]; col_warn = [0.85 0.33 0.10];
fnt = 'Times New Roman';
% bands where pf ~= 43 for > 0.5 s
bnd = [S.ep_t0, S.ep_t1]; if ~isempty(bnd), bnd = bnd(bnd(:, 2) - bnd(:, 1) > 0.5, :); end
% WP switch times (after ARM)
iarm = find(md > 0, 1); if isempty(iarm), iarm = 1; end
tsw = t(find(diff(wp) ~= 0) + 1); tsw = tsw(tsw >= t(iarm));
act = false(n, 1); act(iarm:end) = true;

fig = figure('Name', '14. ZK position and pf vs time', 'Color', 'w');
tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ylab = {'p_1 = z, height (m)', 'p_2 = x, horizontal (m)'};
for k = 1:3
    ax = nexttile(tl); hold(ax, 'on'); box(ax, 'on'); grid(ax, 'on');
    if k < 3
        if ~isempty(hat), v = hat{k}(act & hat{k} ~= 0); elseif ~isempty(raw), v = raw{k}(act & raw{k} ~= 0); else, v = []; end
        if isempty(v), yl = [-1 1]; else, yl = [min(v) - 0.1, max(v) + 0.1]; end
    else
        % free band above 43 for the summary box
        if S.recorded && S.n > 0, cds = unique([S.codes, 43]); yl = [min(cds) - 1, max(cds) + 1 + 0.35 * (max(cds) - min(cds) + 2)]; else, cds = 43; yl = [40 46]; end
    end
    h = background(ax, t, md, wp, seg_ids, cmap, bnd, yl);
    if k < 3
        if ~isempty(raw)
            r = raw{k}; m = new & act & r ~= 0; nclip = nnz(m & (r < yl(1) | r > yl(2)));
            lab = rlab; if nclip > 0, lab = sprintf('%s, %d outside the axis', rlab, nclip); end
            h(end + 1) = plot(ax, t(m), r(m), '.', 'Color', col_raw, 'MarkerSize', 4, 'DisplayName', lab); %#ok<AGROW>
        end
        if ~isempty(hat)
            p = hat{k}; p(~act) = NaN;
            h(end + 1) = plot(ax, t, p, '-', 'Color', col_hat, 'LineWidth', 0.9, 'DisplayName', 'p\_hat (filtered tag)'); %#ok<AGROW>
        end
        if isempty(raw) && isempty(hat), text(ax, 0.5, 0.5, 'position not recorded', 'Units', 'normalized', 'HorizontalAlignment', 'center'); end
        ylabel(ax, ylab{k});
    else
        if S.recorded && S.n > 0
            i = S.idx; p = pf(i);
            h(end + 1) = stairs(ax, t(i), p, 'k-', 'LineWidth', 0.7, 'DisplayName', 'zk\_pf = 10 ins\_state + us\_state'); %#ok<AGROW>
            w = p ~= 43;
            if any(w), h(end + 1) = plot(ax, t(i(w)), p(w), 'o', 'Color', col_warn, 'MarkerSize', 2.5, 'DisplayName', 'pf \neq 43 sample'); end %#ok<AGROW>
            h(end + 1) = yline(ax, 43, '--', 'Color', [0 0.5 0], 'LineWidth', 0.8, 'DisplayName', 'pf 43 (INS converged)'); %#ok<AGROW>
            yticks(ax, cds);
            text(ax, 0.995, 0.97, sprintf('%% pf 43 = %.1f %%, dominant = %d, non-43 episodes = %d, longest = %.2f s', ...
                S.pct43, S.dominant, S.n_ep, S.longest_s), 'Units', 'normalized', 'HorizontalAlignment', 'right', ...
                'VerticalAlignment', 'top', 'BackgroundColor', 'w', 'EdgeColor', [0.3 0.3 0.3], 'Margin', 2, 'FontSize', 8);
        else
            text(ax, 0.5, 0.5, 'pf not recorded', 'Units', 'normalized', 'HorizontalAlignment', 'center', 'FontSize', 8);
        end
        ylabel(ax, 'ZeroKey pf'); xlabel(ax, 'Time (s)');
    end
    for q = 1:numel(tsw)
        x = xline(ax, tsw(q), '-', 'Color', [0.3 0.3 0.3], 'LineWidth', 0.5, 'DisplayName', 'WP switch');
        if q == 1, h(end + 1) = x; else, x.HandleVisibility = 'off'; end %#ok<AGROW>
    end
    ylim(ax, yl); xlim(ax, [t(1) t(end)]);
    text(ax, 0.005, 0.95, sprintf('(%s)', char('a' + k - 1)), 'Units', 'normalized', 'VerticalAlignment', 'top', 'FontSize', 8);
    legend(ax, h, 'Location', 'eastoutside', 'FontName', fnt, 'FontSize', 8, 'Box', 'off');
    set(ax, 'FontName', fnt, 'FontSize', 8, 'GridAlpha', 0.15, 'LineWidth', 0.5, 'Layer', 'top');
end
set(fig, 'Units', 'inches', 'Position', [0.7 0.7 7.16 5.4]);
set(findall(fig, 'Type', 'text'), 'FontName', fnt);
end

function h = background(ax, t, md, wp, seg_ids, cmap, bnd, yl)
% LINE segments (figure-8 colours, alpha 0.12), Turning (grey), pf ~= 43 > 0.5 s (light red); one legend entry each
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
for r = 1:size(bnd, 1)
    p = patch(ax, bnd(r, [1 2 2 1]), yl([1 1 2 2]), [1 0.55 0.55], 'FaceAlpha', 0.3, 'EdgeColor', 'none', 'DisplayName', 'pf \neq 43 for > 0.5 s');
    if r == 1, h(end + 1) = p; else, p.HandleVisibility = 'off'; end %#ok<AGROW>
end
end

function [s, e] = runs(m)
d = diff([0; m(:); 0]); s = find(d == 1); e = find(d == -1) - 1;
end
