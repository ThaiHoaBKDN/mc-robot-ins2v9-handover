function outDir = save_run_log_v6(M, simOut, cfg, logRoot)
%SAVE_RUN_LOG_V2  Saves one run of the INS2v2 model into logs\YYYYMMDD_HHMMSS\ (called by on_sim_stop_v6).
%   INS2v7_XY (Exp\6): log schema 8, config.json xy_stage section, provenance + xy_pen_ctrl_step_v7.m.
%
%   outDir = save_run_log_v6(M, out, cfg)            cfg = ins2v2_cfg resolved by setup_run at InitFcn of THIS Run
%   outDir = save_run_log_v6(M, out, cfg, logRoot)   other log folder (tests)
%
%   Writes:
%     run.csv            time + all channels (columns: runlog_columns_v6 / runlog_fields_v6)
%     run.mat            the SimulationOutput
%     fields.csv         column / unit / description / signal name
%     config.json        the resolved configuration of this Run (user settings, every model parameter,
%                        safety preset, waypoints), run status, ZK events, solver, provenance (hashes)
%     setup_run_copy.m   the exact setup_run.m text used for this Run (read at InitFcn, not at Stop)
%     live_figure.png    the live figure, if live_plots = 'timer' and it is open
%   Every step has its own try/catch; config.json is always written.
    if nargin < 4 || isempty(logRoot)
        logRoot = fullfile(fileparts(get_param(M, 'FileName')), 'logs');
    end
    stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
    outDir = fullfile(logRoot, stamp); n = 1;
    while isfolder(outDir), n = n + 1; outDir = fullfile(logRoot, sprintf('%s_%d', stamp, n)); end
    mkdir(outDir);
    errs = {};

    nRow = 0; names = {};
    try
        [nRow, names] = write_csv(M, simOut, outDir);
    catch ME
        errs{end + 1} = ['run.csv: ' ME.message];
        warning('save_run_log_v6:csv', 'Saving run.csv failed: %s', ME.message);
    end
    try
        save(fullfile(outDir, 'run.mat'), 'simOut', '-v7.3');
    catch ME
        errs{end + 1} = ['run.mat: ' ME.message];
    end
    try
        write_fields_table(M, outDir);
    catch ME
        errs{end + 1} = ['fields.csv: ' ME.message];
    end
    try
        fid = fopen(fullfile(outDir, 'setup_run_copy.m'), 'w', 'n', 'UTF-8');
        fwrite(fid, unicode2native(cfg.setup_text, 'UTF-8')); fclose(fid);
    catch ME
        errs{end + 1} = ['setup_run_copy.m: ' ME.message];
    end

    c = struct();
    c.saved_at = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
    c.model = M;
    c.log_schema_version = 8;                       % 8 = INS2v7_XY (7 = INS2v6, 6 = INS2v5, 5 = INS2v4, 4 = INS2v3, 3 = INS2v2): config = resolved setup_run struct
    c.model_version = cfg.model_version;            % 'v7_xy' (params_internal.m cfg.model_version)
    c.note = cfg.user.note;
    c.n_samples = nRow;
    c.run_status = run_status(simOut, nRow);
    c.save_errors = errs;
    c.config_resolved_at = cfg.resolved_at;         % InitFcn time of this Run
    c.user = cfg.user;                              % setup_run.m values (WP, position source, tag offset, ...)
    c.safety = cfg.safety;
    c.test_mode_relaxed = cfg.test_mode_relaxed;
    c.zk_insmode = cfg.zk_insmode;
    if isfield(cfg, 'sources'), c.sources = cfg.sources; end   % selectors: zk_mode, heading_src, zk_heading_init, theta_ref_mode, pf_pred (resolved)
    c.params = cfg.model;                          % every value the model blocks read (base variable ins2v2)
    c.turn_ctrl = cfg.turn_ctrl;
    if isfield(cfg, 'xy')                           % INS2v7_XY: XY section of setup_run (section 12), resolved
        c.xy_stage = struct('xy_enable', cfg.user.xy_enable, 'r_pen0', cfg.user.r_pen0, 'xy_stage_c', cfg.user.xy_stage_c, ...
            'xy_lim', cfg.user.xy_lim, 'xy_rate', cfg.user.xy_rate, 'units', 'r_pen0 m [fwd left]; xy_stage_c, xy_lim mm; xy_rate mm/s', ...
            'position_source', 'p_hat (PF_Switch output, tag-referenced) + psi (control heading)', ...
            'topics', struct('publish', '/stage/target_pos geometry_msgs/Point [mm] 20 Hz (only xy_enable 1)', ...
                             'subscribe', '/stage/pos geometry_msgs/PointStamped [mm] (log only)'));
    end
    c.live = cfg.live;
    c.waypoints = struct('list', cfg.user.WP, 'columns', {{'z = p1 (height, + up)', 'x = p2 (horizontal, + left facing the wall)'}}, ...
        'unit', 'm', 'meaning', ternary(any(cfg.user.tag_offset ~= 0), 'robot centre (tag_offset set)', 'ZeroKey tag position'));
    c.plane = struct('p1', 'world z (height, + = ceiling)', 'p2', 'world x (horizontal, + = left facing the wall)', ...
        'normal', 'world y (+ = out of the wall)');
    c.columns = names;
    try, c.zk_events = zk_events_v6(M, simOut); catch ME, c.zk_events_error = ME.message; end
    c.solver = struct();
    for f = {'SolverType', 'Solver', 'FixedStep', 'StopTime', 'SimulationMode', 'EnablePacing', 'PacingRate'}
        try, c.solver.(f{1}) = get_param(M, f{1}); catch, end
    end
    try
        c.sim_stop_time = simOut.SimulationMetadata.ModelInfo.StopTime;
        c.sim_elapsed_s = simOut.SimulationMetadata.TimingInfo.ExecutionElapsedWallTime;
        c.sim_per_wall = c.sim_stop_time / c.sim_elapsed_s;
    catch
    end
    c.provenance = provenance(M);
    fid = fopen(fullfile(outDir, 'config.json'), 'w', 'n', 'UTF-8');
    fprintf(fid, '%s\n', jsonencode(sanitize(c), 'PrettyPrint', true)); fclose(fid);

    try
        f = findall(0, 'Type', 'figure', 'Tag', 'ins2v2_live');
        if ~isempty(f), exportgraphics(f(1), fullfile(outDir, 'live_figure.png'), 'Resolution', 150); end
    catch
    end
    if ~c.run_status.ok
        fprintf(2, '[log] RUN DID NOT PRODUCE DATA: %s\n', c.run_status.summary);
    end
    fprintf('[log] %s  (%d samples)\n', outDir, nRow);
end

function [nRow, names] = write_csv(M, simOut, outDir)
    names = runlog_columns_v6(M);
    ts = simOut.runlog;
    t = ts.Time(:); D = squeeze(ts.Data);
    if size(D, 1) ~= numel(t), D = D.'; end
    assert(size(D, 2) == numel(names), 'runlog has %d columns, RL_Mux + runlog_fields_v6 define %d', size(D, 2), numel(names));
    writetable(array2table([t D], 'VariableNames', [{'time'}, names]), fullfile(outDir, 'run.csv'));
    nRow = numel(t);
end

function write_fields_table(M, outDir)
    [~, F] = runlog_columns_v6(M);
    rows = {};
    for i = 1:size(F, 1)
        nm = F{i, 3};
        for k = 1:numel(nm)
            extra = ''; if numel(nm) > 1, extra = sprintf(' [%d/%d]', k, numel(nm)); end
            rows(end + 1, :) = {nm{k}, F{i, 4}, [F{i, 5} extra], F{i, 1}}; %#ok<AGROW>
        end
    end
    writetable(cell2table(rows, 'VariableNames', {'column', 'unit', 'description', 'signal'}), fullfile(outDir, 'fields.csv'), 'Encoding', 'UTF-8');
end

function st = run_status(simOut, nRow)
    st = struct('ok', nRow > 0, 'stop_event', '', 'stop_description', '', 'error_message', '', 'sim_time_s', NaN, 'summary', '');
    try
        ei = simOut.SimulationMetadata.ExecutionInfo;
        st.stop_event = char(string(ei.StopEvent)); st.stop_description = char(string(ei.StopEventDescription));
        if ~isempty(ei.ErrorDiagnostic), st.error_message = char(ei.ErrorDiagnostic.Diagnostic.message); end
    catch
    end
    try, st.sim_time_s = simOut.SimulationMetadata.ModelInfo.StopTime; catch, end
    if nRow == 0 && ~isempty(st.error_message), st.summary = sprintf('error, 0 samples: %s', st.error_message);
    elseif nRow == 0, st.summary = sprintf('0 samples (stop event %s)', st.stop_event);
    else, st.summary = sprintf('%d samples, stop event %s', nRow, st.stop_event); end
end

function P = provenance(M)
    P = struct('matlab', version, 'collected_at', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
    try
        f = get_param(M, 'FileName');
        P.model_file = f; P.model_version = get_param(M, 'ModelVersion'); P.model_dirty = get_param(M, 'Dirty');
        P.model_sha256 = sha256(f);
        P.init_fcn = get_param(M, 'InitFcn'); P.start_fcn = get_param(M, 'StartFcn'); P.stop_fcn = get_param(M, 'StopFcn');
        d = fileparts(f);
        files = {'setup_run.m', 'params_internal.m', 'on_sim_start_v6.m', 'on_sim_stop_v6.m', 'save_run_log_v6.m', ...
                 'runlog_fields_v6.m', 'runlog_columns_v6.m', 'zk_events_v6.m', 'plot_final_results_v6.m', 'dash_timer_v6.m', ...
                 'zk_pos_filter_step_v6.m', 'zk_pos_filter_init_v6.m', 'pacing_clock_v6.m', 'xy_pen_ctrl_step_v7.m'};
        P.scripts = struct('file', files, 'sha256', cellfun(@(x) sha256(fullfile(d, x)), files, 'UniformOutput', false));
    catch ME
        P.error = ME.message;
    end
end

function h = sha256(f)
    h = '';
    if ~isfile(f), return, end
    md = java.security.MessageDigest.getInstance('SHA-256');
    fid = fopen(f, 'r'); b = fread(fid, inf, '*uint8'); fclose(fid);
    md.update(b); h = lower(reshape(dec2hex(typecast(md.digest(), 'uint8'))', 1, []));
end

function v = sanitize(v)
% jsonencode cannot write Inf: store it as the string "Inf"
    if isstruct(v)
        for i = 1:numel(v), for f = fieldnames(v)', v(i).(f{1}) = sanitize(v(i).(f{1})); end, end
    elseif isnumeric(v) && any(isinf(v(:)))
        if isscalar(v), v = sprintf('%g', v); else, v = num2cell(v); v(cellfun(@isinf, v)) = {'Inf'}; end
    end
end

function s = ternary(c, a, b)
    if c, s = a; else, s = b; end
end
