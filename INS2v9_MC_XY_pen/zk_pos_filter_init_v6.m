% INS2v3 copy of Exp\1_zerokey_xsens_imu\zk_pos_filter_init.m (unchanged maths), 2026-11-28.
function s = zk_pos_filter_init_v6()
%ZK_POS_FILTER_INIT  Initial state of zk_pos_filter_step_v6.
    s.p_hat      = zeros(2, 1);
    s.valid      = false;
    s.last_stamp = 0;
    s.last_z     = zeros(2, 1);
    s.last_v     = zeros(2, 1);
    s.speed      = 0;
    s.t_stale    = 0;
    s.t_reject   = 0;
    s.reject     = false;
    s.reconverge = false;
    s.innov_norm = 0;
end
