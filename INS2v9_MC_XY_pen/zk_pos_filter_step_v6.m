function [s, out] = zk_pos_filter_step_v6(s, z, v_zk, psi, stamp, P)
%ZK_POS_FILTER_STEP_V3  One 100 Hz step of the ZeroKey position estimator (wall plane [p1; p2]).
%   INS2v3 copy of Exp\1_zerokey_xsens_imu\zk_pos_filter_step.m (2026-11-28). Only change: optional P.hold
%   (true = no prediction step, correction only). Without P.hold or with P.hold = false: identical maths.
%   psi = the CONTROLLER heading (ZK heading in 'zk_only'), used only in the stale-velocity fallback.
%
%   [s, out] = zk_pos_filter_step_v6(s, z, v_zk, psi, stamp, P)
%
%   Why: ZeroKey position is a sawtooth (smooth drift, then an ultrasonic snap-back every 1-2 s)
%   while ZeroKey velocity is good. So integrate velocity every step and let position correct the
%   estimate only slowly (time constant tau). See test_posfilt_offline.m.
%
%   s     : state from zk_pos_filter_init_v6 (pure function: all state is in s, codegen-compatible)
%   z     : raw position [p1; p2] [m], held between samples
%   v_zk  : raw velocity [p1_dot; p2_dot] [m/s], held between samples
%   psi   : heading [rad] from IMU, p1 axis toward p2 axis
%   stamp : header stamp [s] of the position message (0 if not available)
%   P     : struct with Ts, Ts_zk, tau, gate, t_reject_max, reset_dist,
%                       t_v_stale, t_fb_max, k_reconverge
%
%   out.p_hat [2x1], out.innov_norm [m] (last new sample), out.reject (1 while the latest sample was
%   rejected), out.v_stale (1 while the velocity fallback/hold is active), out.is_new, out.valid

    z = z(:);  v_zk = v_zk(:);

    %% New position sample?  Stamp when available, otherwise value change.
    % Value change is also checked so a publisher that leaves the stamp empty still works.
    is_new = (stamp ~= s.last_stamp) || any(z ~= s.last_z);
    s.last_stamp = stamp;
    s.last_z     = z;
    % Before the first message the subscriber holds exactly (0, 0)
    z_ok = is_new && (z(1) ~= 0 || z(2) ~= 0);

    %% Velocity: ZeroKey, or last speed along the IMU heading if stale
    u_hat = [cos(psi); sin(psi)];
    if any(v_zk ~= s.last_v)
        s.last_v  = v_zk;
        s.t_stale = 0;
        s.speed   = v_zk' * u_hat;     % signed speed along the body axis at the last good sample
    else
        s.t_stale = s.t_stale + P.Ts;
    end
    v_stale = s.t_stale > P.t_v_stale;
    if ~v_stale
        v_wall = v_zk;
    elseif s.t_stale <= P.t_v_stale + P.t_fb_max
        v_wall = s.speed * u_hat;
    else
        v_wall = [0; 0];               % do not dead-reckon on an old speed forever
    end

    %% Prediction (INS2v3: skipped while P.hold = true, i.e. pf_pred_hold and |v_cmd| < 0.01 m/s; correction only)
    if isfield(P, 'hold') && P.hold
        v_wall = [0; 0];
    end
    if s.valid
        s.p_hat = s.p_hat + P.Ts * v_wall;
    end

    %% Correction: only on a new sample
    if z_ok
        if ~s.valid
            % First valid sample
            s.p_hat = z;
            s.valid = true;
            s.innov_norm = 0;
            s.reject = false;
            s.t_reject = 0;
            s.reconverge = false;
        else
            innov = z - s.p_hat;
            n = sqrt(innov' * innov);
            s.innov_norm = n;
            alpha = P.Ts_zk / P.tau;
            if n > P.reset_dist
                % Far off: the estimate can no longer be trusted
                s.p_hat = z;
                s.reject = false;
                s.t_reject = 0;
                s.reconverge = false;
            elseif s.reconverge
                % Rejections lasted too long: the sensor has really moved, pull in with a larger gain
                s.p_hat = s.p_hat + min(1, P.k_reconverge * alpha) * innov;
                s.reject = false;
                if n < P.gate
                    s.reconverge = false;
                    s.t_reject = 0;
                end
            elseif n < P.gate
                s.p_hat = s.p_hat + alpha * innov;
                s.reject = false;
                s.t_reject = 0;
            else
                s.reject = true;
            end
        end
    end
    % The rejection timer runs from the first rejected sample until a sample is accepted, so it
    % also expires if the samples stop arriving in the middle of a rejection streak.
    if s.reject
        s.t_reject = s.t_reject + P.Ts;
        if s.t_reject > P.t_reject_max
            s.reconverge = true;
        end
    end

    %% Output (raw position until the estimator is initialised)
    out.p_hat      = s.p_hat;
    if ~s.valid
        out.p_hat  = z;
    end
    out.innov_norm = s.innov_norm;
    out.reject     = double(s.reject);
    out.v_stale    = double(v_stale);
    out.is_new     = double(is_new);
    out.valid      = double(s.valid);
end
