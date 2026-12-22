function on_sim_start_v6(M)
%ON_SIM_START_V2  StartFcn of Tracked_UGV_ZeroKey_INS2v7_XY_20261201 (INS2v7_XY; file name kept from INS2v6).
%   - Marks this Run with a token (base variable ins2v2_run). on_sim_stop_v6 saves a log ONLY for a Run that has a
%     token, so an Update Diagram / compile never re-saves an old 'out' (cause of the empty log 20261127_213650).
%   - live_plots = 'timer': starts the live figure (MATLAB timer, outside the simulation loop).
%   The configuration was resolved by setup_run at InitFcn of this Run (base variable ins2v2_cfg).
    if nargin < 1 || isempty(M), M = bdroot(gcs); end
    cfg = evalin('base', 'ins2v2_cfg');
    tok = struct('model', M, 'started', datetime('now'), 'resolved_at', cfg.resolved_at, 'cfg', cfg);
    assignin('base', 'ins2v2_run', tok);
    if strcmp(cfg.live.live_plots, 'timer')
        try
            dash_timer_v6('start', M, cfg);
        catch ME
            warning('on_sim_start_v6:timer', 'Live figure not started: %s', ME.message);
        end
    end
end
