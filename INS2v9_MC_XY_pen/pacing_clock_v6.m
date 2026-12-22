function t = pacing_clock_v6()
%PACING_CLOCK_V6  Wall-clock time [s] for the INS2v4/v5 pacing check (Guards/pacing_check, coder.extrinsic).
%   Monotonic PC clock: toc of a private tic id (does not touch the user's tic/toc).
    persistent t0
    if isempty(t0)
        t0 = tic;
    end
    t = toc(t0);
end
