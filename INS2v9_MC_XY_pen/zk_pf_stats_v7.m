function S = zk_pf_stats_v7(t, pf, stamp, md)
%ZK_PF_STATS_V7  ZeroKey status pf (= 10*ins_state + us_state, 43 = INS converged) statistics of one run (INS2v7_XY,
%   2026-12-02). Post-run only; not used by the controller.
%   S = zk_pf_stats_v7(t, pf, stamp, md)
%     t      [n] model time (s)
%     pf     [n] zk_pf column (latest /zerokey/ins_state, /us_state; un-stamped, not associated with the position)
%     stamp  [n] zk_stamp column (header stamp of the last /zerokey/position message); [] = use every sample
%     md     [n] mission mode id 0 wait, 1 Goto Start, 2 Turning, 3 Line, 4 Stop; [] = whole log
%   Evaluated on NEW ZeroKey samples (zk_stamp changes, no zero-order-hold repeats) from ARM (first mode ~= 0) to
%   the first Stop sample. S fields: recorded, n, pct43, dominant, codes, idx (rows of the new samples used),
%   n_ep, longest_s, ep_t0, ep_t1 (non-43 episodes, s), warn (pct43 < 90 or dominant ~= 43).
S = struct('recorded', ~isempty(pf), 'n', 0, 'pct43', NaN, 'dominant', NaN, 'codes', [], 'idx', [], ...
    'n_ep', 0, 'longest_s', 0, 'ep_t0', zeros(0, 1), 'ep_t1', zeros(0, 1), 'warn', false);
if ~S.recorded, return, end
t = t(:); pf = pf(:); n = numel(t);
a = 1; z = n;
if ~isempty(md)
    md = md(:); i = find(md > 0, 1); if ~isempty(i), a = i; end
    i = find(md == 4, 1); if ~isempty(i) && i >= a, z = i; end
end
if isempty(stamp)
    new = true(n, 1);
else
    stamp = stamp(:); new = [false; diff(stamp) ~= 0] & stamp > 0;
end
idx = find(new); idx = idx(idx >= a & idx <= z);
if isempty(idx), idx = (a:z)'; end
p = pf(idx);
S.idx = idx; S.n = numel(idx); S.pct43 = 100 * mean(p == 43); S.dominant = mode(p); S.codes = unique(p).';
% non-43 episodes on the sequence of new samples; an episode ends at the next sample with pf 43 (or at the window end)
m = p ~= 43; st = find(diff([0; m]) == 1); en = find(diff([m; 0]) == -1);
t1 = zeros(numel(st), 1);
for q = 1:numel(st)
    if en(q) < numel(idx), t1(q) = t(idx(en(q) + 1)); else, t1(q) = t(z); end
end
S.ep_t0 = t(idx(st)); S.ep_t1 = t1; S.n_ep = numel(st);
if S.n_ep > 0, S.longest_s = max(S.ep_t1 - S.ep_t0); end
S.warn = S.pct43 < 90 || S.dominant ~= 43;
end
