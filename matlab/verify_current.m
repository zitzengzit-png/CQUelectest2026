function verify_current()
%VERIFY_CURRENT 用当前固件参数验证 1 kHz 内环 / M 法测速 / 姿态外推。
%   对比：旧架构（balance_model 的 sim_balance，250/50/10 Hz、线性外推）
%         vs 当前架构（1 kHz/250/25 Hz、20 ms 滑动窗、MPU 1 kHz、FastAtt）
%   两组使用 robot_config.h 中的同一组增益。

api = balance_model('api');
C   = read_robot_config();
P   = api.params(12);
D   = api.derive(P);

c = struct('Kp',C.PID_ATT_KP_PITCH,'Kd',C.PID_ATT_KD_PITCH,'ff',C.PID_ATT_FF_SPEED, ...
    'kp_speed',C.PID_SPEED_KP,'ki_speed',C.PID_SPEED_KI,'kd_speed',C.PID_SPEED_KD, ...
    'kp_pos',C.PID_POS_KP_DISTANCE,'kd_pos',C.PID_POS_KD_DISTANCE, ...
    'max_speed',C.PID_POS_MAX_SPEED_MPS,'max_pitch',C.PID_SPEED_MAX_PITCH_DEG, ...
    'u_max',C.PID_ATT_MAX_PWM,'dead',C.MOTOR_DEADBAND_PWM, ...
    'eps',C.MOTOR_DEADBAND_SMOOTH_EPS,'comp',C.MOTOR_DEADBAND_COMP_ENABLE, ...
    'mpc',pi*C.WHEEL_DIAMETER_M/C.ENCODER_COUNTS_PER_REV, ...
    'T_in',1/1000,'T_mid',1/250,'T_out',1/25, ...
    'win',0.020,'Td_ang',0.011,'Td_rate',0.002, ...
    'Tcomp',C.PID_DELAY_COMP_LEGACY_S);

fprintf('\n===== 当前固件算法仿真（12 V；增益取自 robot_config.h）=====\n');
fprintf('内环 %.0f Hz / 速度 %.0f Hz / 位置 %.0f Hz；测速窗 %.0f ms；MPU 延迟 %.1f ms；MS 延迟 %.1f ms\n', ...
    1/c.T_in, 1/c.T_mid, 1/c.T_out, c.win*1e3, c.Td_rate*1e3, c.Td_ang*1e3);
fprintf('Kp=%.1f  Kd=%.2f  ff=%.0f  kp_spd=%.2f  ki_spd=%.2f  kp_pos=%.2f\n\n', ...
    c.Kp, c.Kd, c.ff, c.kp_speed, c.ki_speed, c.kp_pos);

fprintf('%-12s %-14s %12s %14s\n','场景','指标','旧架构','当前架构');

A = run_one(P,D,c,'stand',   5.0, 0,   0,   4.0, []);
B = api.sim(P,D,c.Kp,c.Kd,P.Td_imu,5.0,0,'stand',c.kp_speed,c.kp_pos,0,4.0,true);
pr('释放 5°','max|tilt| deg', A.maxth, B.max_tilt);
pr('','settle s',            A.settle, B.settle);

A = run_one(P,D,c,'stand',   0, 0,   0,   4.0, [0.5 0.65 1.5]);
B = api.sim(P,D,c.Kp,c.Kd,P.Td_imu,0,0,'stand',c.kp_speed,c.kp_pos,0,4.0,true, ...
            struct('push',[0.5 0.65 1.5]));
pr('推 1.5N','max|x| cm', A.maxx*100, B.max_x*100);
pr('','x@3s cm',          A.x3*100,   B.x_3s*100);

A = run_one(P,D,c,'position',0, 0, 0.30, 4.0, []);
B = api.sim(P,D,c.Kp,c.Kd,P.Td_imu,0,0,'position',c.kp_speed,c.kp_pos,0.30,4.0,true);
pr('位置 +0.30m','rise s',      A.rise, B.rise);
pr('','overshoot %',            A.ovs,  B.overshoot);
pr('','err@4s cm',              A.err*100, (B.x_end-0.30)*100);

A = run_one(P,D,c,'speed',0, 0.40, 0, 3.0, []);
B = api.sim(P,D,c.Kp,c.Kd,P.Td_imu,0,0,'speed',c.kp_speed,c.kp_pos,0.40,3.0,true);
pr('速度 0.40m/s','overshoot %', A.ovs, B.overshoot);
pr('','v_end m/s',              A.vend, B.v_end);

fprintf('\n（旧架构 = balance_model 的 sim_balance：250/50/10 Hz、4 ms 测速窗、线性外推）\n');
end

% ---------------------------------------------------------------
function R = run_one(P,D,c,mode,th0,ref_spd,ref_pos,Tsim,push)
dt = 0.0005; n = round(Tsim/dt);
n_in  = max(1,round(c.T_in/dt));
n_mid = max(1,round(c.T_mid/dt));
n_out = max(1,round(c.T_out/dt));
n_win = max(1,round(c.win/dt));
nd_a  = max(1,round(c.Td_ang/dt));
nd_r  = max(1,round(c.Td_rate/dt));

m=P.m_body; l=P.l; Jp=P.Jp; Rr=P.R; M=D.M; g=9.81;
th=th0*pi/180; thd=0; x=0; xd=0;
buf_th=th*ones(1,nd_a+1); buf_w=zeros(1,nd_r+1);
cnt_hist=zeros(1,n_win+1);
th_ref_deg=0; v_ref=0; v_meas=0; u_hold=0; th_est=0;
e_p_last=0; e_v_last=0; i_v=0;

pos_mode = strcmp(mode,'position'); spd_mode = pos_mode || strcmp(mode,'speed');
if pos_mode, ref=ref_pos; else, ref=ref_spd; end

rt=zeros(n,1); rth=zeros(n,1); rx=zeros(n,1); rv=zeros(n,1); ru=zeros(n,1);
for i=1:n
    t=(i-1)*dt;
    Fd=0; if ~isempty(push) && t>=push(1) && t<push(2), Fd=push(3); end

    if pos_mode && mod(i-1,n_out)==0
        e_p=ref-x; d_p=(e_p-e_p_last)/c.T_out; e_p_last=e_p;
        v_ref=max(min(c.kp_pos*e_p+c.kd_pos*d_p,c.max_speed),-c.max_speed);
    elseif spd_mode
        v_ref=ref;
    else
        v_ref=0;
    end

    if spd_mode && mod(i-1,n_mid)==0
        y=buf_th(1); w=buf_w(1);
        e_v=v_ref-v_meas; d_v=(e_v-e_v_last)/c.T_mid; e_v_last=e_v;
        thr=c.kp_speed*e_v+c.kd_speed*d_v;
        if c.ki_speed>0
            sat=abs(thr)>=c.max_pitch;
            if ~(sat && e_v*thr>0), i_v=i_v+e_v*c.T_mid; end
            lim=c.max_pitch/c.ki_speed; i_v=max(min(i_v,lim),-lim);
            thr=thr+c.ki_speed*i_v;
        end
        th_ref_deg=max(min(thr,c.max_pitch),-c.max_pitch);
    end

    % --- FastAtt 锚点：每个 MS 帧都更新（与固件主循环一致，与模式无关）---
    if mod(i-1,n_mid)==0
        th_est = buf_th(1) + buf_w(1)*c.Tcomp;
    end

    if mod(i-1,n_in)==0
        w=buf_w(1);
        th_est=th_est+w*c.T_in;                  % 1 kHz 积分
        th_ref=th_ref_deg*pi/180;
        u=c.Kp*((th_est-th_ref)*180/pi)+c.Kd*(w*180/pi)+c.ff*v_meas;
        u=max(min(u,c.u_max),-c.u_max);
        uc=u; if c.comp, uc=u+c.dead*tanh(u/c.eps); uc=max(min(uc,c.u_max),-c.u_max); end
        u_hold=uc;
    end

    tau_m=D.Kt_count*u_hold-(D.tau_stall/D.v_nl)*xd;
    tau=tau_m-P.fric_pwm*D.Kt_count*tanh(xd/P.v_eps);
    F=2*tau/Rr+Fd;
    Am=[M, m*l*cos(th); m*l*cos(th), Jp];
    bb=[F+m*l*thd^2*sin(th); m*g*l*sin(th)+Fd*l*cos(th)];
    acc=Am\bb;
    xd=xd+acc(1)*dt; x=x+xd*dt; thd=thd+acc(2)*dt; th=th+thd*dt;
    buf_th=[buf_th(2:end),th]; buf_w=[buf_w(2:end),thd];

    cnt=round(x/c.mpc); cnt_hist=[cnt_hist(2:end),cnt];
    if mod(i-1,n_mid)==0
        v_meas=(cnt_hist(end)-cnt_hist(1))*c.mpc/c.win;
    end
    rt(i)=t; rth(i)=th*180/pi; rx(i)=x; rv(i)=xd; ru(i)=u_hold;
end

R.t=rt; R.th=rth; R.x=rx; R.v=rv; R.u=ru;
R.maxth=max(abs(rth)); R.maxx=max(abs(rx)); R.x3=rx(min(n,round(3/dt)));
R.vend=rv(end);
R.settle=0; k=find(abs(rth)>1.0,1,'last'); if ~isempty(k)&&k<n, R.settle=rt(k+1); end
if pos_mode && abs(ref)>1e-6
    a=find(rx>=0.1*ref,1); b=find(rx>=0.9*ref,1);
    if isempty(a)||isempty(b), R.rise=NaN; else, R.rise=(b-a)*dt; end
    R.ovs=max(0,(max(rx)-ref)/abs(ref)*100); R.err=rx(end)-ref;
elseif strcmp(mode,'speed') && abs(ref)>1e-6
    a=find(rv>=0.1*ref,1); b=find(rv>=0.9*ref,1);
    if isempty(a)||isempty(b), R.rise=NaN; else, R.rise=(b-a)*dt; end
    R.ovs=max(0,(max(rv)-ref)/abs(ref)*100); R.err=rv(end)-ref;
else
    R.rise=NaN; R.ovs=0; R.err=0;
end
end

function pr(nm, idx, a, b)
fprintf('%-12s %-14s %12.3f %14.3f\n', nm, idx, a, b);
end

