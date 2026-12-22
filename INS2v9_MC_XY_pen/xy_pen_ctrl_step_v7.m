function [s_star, s_cmd, clamped] = xy_pen_ctrl_step_v7(p_tag, psi, mode, wp_a, wp_b, s_last, X, tag_offset)
%XY_PEN_CTRL_STEP_V7  One step of the INS2v7_XY stage target (called by the block XY_PenCtrl/xy_pen_ctrl every 0.01 s,
%   and by the offline unit test). No state inside: the caller keeps s_last (= previous s_cmd).
%
%   p_tag      [2] m    tag-referenced controller position p_hat (PF_Switch output) [p1 p2]
%   psi        rad      control heading (same psi as the controller and the tag_offset block)
%   mode       [4]      chart mode flags [Goto Turning Line Stop]
%   wp_a, wp_b [2] m    current segment A = WP_prev (WP1), B = WP_target (WP2)
%   s_last     [2] mm   previous command (initial = X.c)
%   X          struct   ins2v2.xy: r_pen0 [m], c [mm], lim [mm], rate [mm/s], Ts [s]
%   tag_offset [2] m    ins2v2.tag_offset [fwd left]
%   s_star     [2] mm   target before clamp / rate limit (stage X = forward, Y = left)
%   s_cmd      [2] mm   clamped to X.lim, then rate limited to X.rate
%   clamped    0/1      s_star outside X.lim on either axis
%
%   Line_Tracking (step 0 replay, 00_admin\xy_replay_v6_20261201\REPORT.md section 1):
%     d = r_pen0 - tag_offset; c0 = p_tag + R(psi)*d; u = unit(B - A); p* = A + (u'*(c0 - A))*u;
%     ds = R(psi)'*(p* - p_tag) - d; s* = c + 1000*ds.     R(psi) = [cos -sin; sin cos].
%   Other modes: s* = c.
%#codegen
    c = X.c(:);
    s_star = c;
    if mode(3) > 0.5
        d = X.r_pen0(:) - tag_offset(:);
        cs = cos(psi); sn = sin(psi);
        R = [cs -sn; sn cs];
        p = p_tag(:); A = wp_a(:);
        c0 = p + R * d;
        u = wp_b(:) - A;
        L = sqrt(u(1)^2 + u(2)^2);
        if L > 1e-9
            u = u / L;
            p_star = A + (u' * (c0 - A)) * u;
            ds = R' * (p_star - p) - d;
            s_star = c + 1000 * ds;
        end
    end
    lo = X.lim(1); hi = X.lim(2);
    clamped = double(any(s_star < lo | s_star > hi));
    s_cl = min(max(s_star, lo), hi);
    dmax = X.rate * X.Ts;
    s_cmd = s_last(:) + min(max(s_cl - s_last(:), -dmax), dmax);
end
