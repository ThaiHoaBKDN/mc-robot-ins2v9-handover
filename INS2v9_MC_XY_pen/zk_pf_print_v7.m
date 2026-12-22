function zk_pf_print_v7(S)
%ZK_PF_PRINT_V7  One console line with the ZeroKey pf statistics of zk_pf_stats_v7 (INS2v7_XY, 2026-12-02), and a
%   warning line on stderr when the ZeroKey INS was not converged (pf 43 < 90 % or dominant pf ~= 43).
%   No dialog box, no beep. Called by on_sim_stop_v6 after the ZK vs Xsens summary.
if ~S.recorded || S.n == 0
    fprintf('ZK pf: not recorded\n');
    return
end
fprintf('ZK pf: 43 = %.1f %% (dominant %d)\n', S.pct43, S.dominant);
if S.warn
    fprintf(2, 'WARNING: ZeroKey INS not converged (pf %d) %s check before trusting heading/position\n', S.dominant, char(8212));
end
end
