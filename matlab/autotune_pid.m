function autotune_pid(method, budget, max_time_s)
%AUTOTUNE_PID  在仿真里自动整定**全部可调** PID 参数（共模 11 个 + yaw 3 个）
%
%   method：
%     'pattern'       坐标模式搜索（默认，**不需要任何工具箱**，可移植）
%     'patternsearch' Global Optimization Toolbox
%     'fmincon'       Optimization Toolbox（SQP）
%     'fminsearch'    基座 MATLAB（Nelder-Mead + 罚函数边界）
%
%   阶段 1（共模，11 个参数，与固件宏一一对应）：
%     kp_pitch   PID_ATT_KP_PITCH           平衡内环 P   [PWM/deg]
%     kd_pitch   PID_ATT_KD_PITCH           平衡内环 D   [PWM/(deg/s)]
%     kp_speed   PID_SPEED_KP               速度中环 P   [deg/(m/s)]
%     kd_speed   PID_SPEED_KD               速度中环 D   [deg/(m·s/s)]
%     kp_pos     PID_POS_KP_DISTANCE        位置外环 P   [1/s]
%     kd_pos     PID_POS_KD_DISTANCE        位置外环 D   [-]
%     ff_scale   PID_ATT_FF_SPEED（×系数）   速度前馈倍率
%     comp_pwm   MOTOR_DEADBAND_PWM         摩擦前馈幅值 [PWM]
%     comp_eps   MOTOR_DEADBAND_SMOOTH_EPS  tanh 平滑区  [PWM]
%     max_pitch  PID_SPEED_MAX_PITCH_DEG    目标倾角限幅 [deg]
%     delay_comp PID_DELAY_COMP_S           延迟补偿时间 [s]
%
%   阶段 2（yaw，3 个参数）：
%     kp_yaw / ki_yaw / yaw_angle_kp   —— 对 tau_yaw = 50/80/150 ms **平均**最优
%     （偏航对象时间常数未知，单点调参没有意义，所以按三种情况取平均代价）
%
%   用法：
%     autotune_pid                    % pattern, 400 evals / 420 s
%     autotune_pid('patternsearch')
%     autotune_pid('fmincon', 400, 600)
%     autotune_pid(400, 600)          % 兼容旧用法
%
%   输出：matlab/logs/tuned_pid.txt（可直接抄进 robot_config.h）

if nargin < 1 || isempty(method), method = 'pattern'; end
if isnumeric(method)
    if nargin >= 2, max_time_s = budget; else, max_time_s = 420; end
    budget = method;
    method = 'pattern';
else
    if nargin < 2 || isempty(budget),     budget = 400;     end
    if nargin < 3 || isempty(max_time_s), max_time_s = 420; end
end

api = balance_model('api');
P0  = api.params(12.0);
D   = api.derive(P0);
Td  = P0.Td_imu;

cases = {'stand','step','speed','push','bias'};
W.stand = 1.2; W.step = 1.5; W.speed = 1.0; W.push = 1.2; W.bias = 0.5;

% ---- 参数表：{名字, 下界, 上界, 初始绝对步长} ----
spec = {
  'kp_pitch',   60,    600,   40;
  'kd_pitch',   2,     40,    3;
  'kp_speed',   4,     40,    3;
  'kd_speed',   0,     20,    2;
  'kp_pos',     0.3,   4.0,   0.4;
  'kd_pos',     0,     2.0,   0.10;
  'ff_scale',   0.60,  1.40,  0.15;
  'comp_pwm',   0,     340,   40;
  'comp_eps',   5,     60,    8;
  'max_pitch',  8,     15,    1.5;
  'delay_comp', 0.000, 0.012, 0.003;   % 上界=实测延迟+2 ms：再大会变成"过预测"，
                                        % 无噪声调参时表现为免费超前，实车却放大陀螺噪声
};
names = spec(:,1);
lo    = cell2mat(spec(:,2))';
hi    = cell2mat(spec(:,3))';
stp0  = cell2mat(spec(:,4))';

x0 = [P0.kp_pitch, P0.kd_pitch, P0.kp_speed, P0.kd_speed, P0.kp_pos, P0.kd_pos, ...
      1.0, P0.comp_pwm, P0.dead_eps, P0.max_pitch, P0.t_delay_comp];
base_ff = P0.ff_speed;

fprintf('==============================================================\n');
fprintf(' PID auto-tune   method = %s   (%d params)\n', method, numel(x0));
fprintf(' start: ');
for i = 1:numel(x0), fprintf('%s=%.3g ', names{i}, x0(i)); end
fprintf('\n');
fprintf(' budget=%d evals, max %.0f s\n', budget, max_time_s);
fprintf('--------------------------------------------------------------\n');

t_start = tic;
evals = 1;
best  = x0;
Jbest = total_cost(best, api, P0, D, Td, base_ff, cases, W);
fprintf(' [%3d] J=%9.4f  (start)\n', evals, Jbest);

if strcmpi(method, 'pattern')
    step  = stp0;
    tol   = (hi - lo) * 0.004;          % 步长小于量程 0.4% 停止
    while any(step > tol) && (evals < budget) && (toc(t_start) < max_time_s)
        improved = false;
        for i = 1:numel(best)
            for s = [1 -1]
                if (evals >= budget) || (toc(t_start) >= max_time_s), break; end
                xc = best;
                xc(i) = min(max(best(i) + s*step(i), lo(i)), hi(i));
                if xc(i) == best(i), continue; end
                Jc = total_cost(xc, api, P0, D, Td, base_ff, cases, W);
                evals = evals + 1;
                if Jc < Jbest - 1e-5
                    best = xc; Jbest = Jc; improved = true;
                    fprintf(' [%3d] J=%9.4f  %-10s %+g -> %.4g\n', ...
                            evals, Jbest, names{i}, s*step(i), best(i));
                    break;
                end
            end
        end
        if ~improved
            step = step / 2;
            fprintf('       (no improvement, step/2)\n');
        end
    end
else
    lb = lo; ub = hi;
    obj = @(z) total_cost(z, api, P0, D, Td, base_ff, cases, W);
    out = struct('funcCount', NaN);
    switch lower(method)
        case 'patternsearch'
            opts = optimoptions('patternsearch', 'Display', 'iter', ...
                                'MaxFunctionEvaluations', budget, 'MaxTime', max_time_s, ...
                                'StepTolerance', 1e-3, 'PollMethod', 'GPSPositiveBasis2N');
            [z, Jbest, ~, out] = patternsearch(obj, x0, [],[],[],[], lb, ub, [], opts);
        case 'fmincon'
            opts = optimoptions('fmincon', 'Display', 'iter', 'Algorithm', 'sqp', ...
                                'MaxFunctionEvaluations', budget, 'MaxIterations', 300);
            [z, Jbest, ~, out] = fmincon(obj, x0, [],[],[],[], lb, ub, [], opts);
        case 'fminsearch'
            pen = @(z) obj(z) + 1e-3*sum(max(0, lb - z).^2 + max(0, z - ub).^2);
            o = optimset('Display','iter','MaxFunEvals',budget,'MaxIter',800, ...
                         'TolX',1e-4,'TolFun',1e-4);
            [z, Jbest, ~, out] = fminsearch(pen, x0, o);
        otherwise
            error('unknown method ''%s''', method);
    end
    best  = min(max(z, lo), hi);
    Jbest = total_cost(best, api, P0, D, Td, base_ff, cases, W);
    if isfield(out,'funcCount') && isfinite(out.funcCount), evals = out.funcCount; end
    fprintf(' %s done: J=%.4f\n', lower(method), Jbest);
end

J0 = total_cost(x0, api, P0, D, Td, base_ff, cases, W);
fprintf('--------------------------------------------------------------\n');
fprintf(' evals=%d  time=%.1f s  J: %.4f -> %.4f  (%.0f%% lower)\n', ...
        evals, toc(t_start), J0, Jbest, 100*(1-Jbest/J0));

% ================= 阶段 2：yaw（3 参数，按 tau 平均） =================
taus = [0.05 0.08 0.15];
spec_y = {'kp_yaw', 3, 80, 8; 'ki_yaw', 20, 800, 80; 'yaw_angle_kp', 0.5, 20, 1.5};
loy = cell2mat(spec_y(:,2))'; hiy = cell2mat(spec_y(:,3))'; sty = cell2mat(spec_y(:,4))';
xy  = [P0.kp_yaw, P0.ki_yaw, P0.kp_angle];
xy_start = xy;                      % 优化前的 yaw（写进 baseline 行用）
Jy  = @(z) yaw_cost(z, api, D, Td, taus);
Jy0 = Jy(xy);
Jy_start = Jy0;
yaw_budget = min(60, max(10, budget - evals));
yaw_evals  = 0;
fprintf('\n--- stage 2: yaw (averaged over tau = 50/80/150 ms) ---\n');
fprintf(' start: kp=%.1f ki=%.1f angle_kp=%.2f   Jyaw=%.4f\n', xy, Jy0);
if strcmpi(method,'pattern')
    stepy = sty; toly = (hiy-loy)*0.006;
    while any(stepy > toly) && (yaw_evals < yaw_budget)
        improved = false;
        for i = 1:numel(xy)
            for s = [1 -1]
                zc = xy; zc(i) = min(max(xy(i) + s*stepy(i), loy(i)), hiy(i));
                if zc(i) == xy(i), continue; end
                Jc = Jy(zc); yaw_evals = yaw_evals + 1;
                if Jc < Jy0 - 1e-6
                    xy = zc; Jy0 = Jc; improved = true;
                    fprintf(' [y%2d] Jyaw=%.4f  %-12s %+g -> %.4g\n', ...
                            yaw_evals, Jy0, spec_y{i,1}, s*stepy(i), xy(i));
                    break;
                end
            end
        end
        if ~improved, stepy = stepy/2; end
    end
else
    objy = @(z) yaw_cost(z, api, D, Td, taus);
    oy = optimoptions('patternsearch','Display','off','MaxFunctionEvaluations',yaw_budget, ...
                      'StepTolerance',1e-3);
    zy = patternsearch(objy, xy, [],[],[],[], loy, hiy, [], oy);
    if Jy(zy) < Jy0, xy = zy; Jy0 = Jy(zy); end
    yaw_evals = yaw_budget;
end
evals = evals + yaw_evals;
fprintf(' yaw: kp=%.1f ki=%.1f angle_kp=%.2f   Jyaw %.4f -> %.4f\n', ...
        xy, Jy_start, Jy0);

% ================= 验证（带噪声）+ 相位裕度 =================
fprintf('\n validation of common-mode (noise 0.15 deg / 1 deg/s rms):\n');
fprintf('   baseline: '); fprintf('%.3g ', x0); fprintf('\n');
fprintf('   tuned   : '); fprintf('%.3g ', best); fprintf('\n');
for c = 1:numel(cases)
    Rb = run_case(x0,  api, P0, D, Td, base_ff, cases{c}, true);
    Rt = run_case(best,api, P0, D, Td, base_ff, cases{c}, true);
    [vb, nm] = case_metrics(Rb, cases{c});
    vt = case_metrics(Rt, cases{c});
    fprintf(' %s:\n', cases{c});
    for k = 1:numel(vb)
        fprintf('   %-18s %10.2f  ->  %10.2f\n', nm{k}, vb(k), vt(k));
    end
end

% ---- yaw 验证：速率 45°/s 与角度 90°，tau=50/80/150 ms ----
fprintf('\n validation of yaw:\n');
fprintf('   %-5s %4s %10s %8s %12s %8s %10s\n', ...
        'set','tau','rate ovs','rise','angle ovs','rise','w_peak');
Yb = api.design_yaw(D, 0.08, 2*pi*4);
for tag = 1:2
    if tag == 1
        kpd = P0.kp_yaw; kid = P0.ki_yaw; kap = P0.kp_angle; nm = 'base';
    else
        kpd = xy(1);     kid = xy(2);     kap = xy(3);     nm = 'tuned';
    end
    Yt = Yb; Yt.kp = kpd*180/pi; Yt.ki = kid*180/pi;
    for k = 1:numel(taus)
        Rr = api.sim_yaw(D, Yt, taus(k), 45.0, 1.0, Td);
        Ra = api.sim_yaw_angle(D, Yt, taus(k), 90.0, 1.5, Td, kap, 180);
        fprintf('   %-5s %4.0f %9.1f%% %7.2fs %11.1f%% %7.2fs %8.0f deg/s\n', ...
                nm, taus(k)*1e3, Rr.overshoot, Rr.rise, Ra.overshoot, Ra.rise, Ra.w_peak);
    end
end

[wc_0, pm_0, tm_0] = api.delay_margin(D, x0(1)*180/pi,   x0(2)*180/pi);
[wc_b, pm_b, tm_b] = api.delay_margin(D, best(1)*180/pi, best(2)*180/pi);
pm10_0 = pm_0 - wc_0*Td*180/pi;
pm10_b = pm_b - wc_b*Td*180/pi;
fprintf('\n gain crossover: %.1f -> %.1f rad/s\n', wc_0, wc_b);
fprintf(' PM (no delay) : %.1f -> %.1f deg\n', pm_0, pm_b);
fprintf(' PM @%.0f ms    : %.1f -> %.1f deg   (limit 40)\n', Td*1e3, pm10_0, pm10_b);
fprintf(' delay margin  : %.1f -> %.1f ms    (limit %.0f)\n', tm_0*1e3, tm_b*1e3, Td*1e3);
fprintf(' verdict       : %s\n', api.ternary((pm10_b >= 40) && (tm_b >= Td), 'PASS', 'FAIL'));

% ================= 输出建议 =================
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
logdir = fullfile(here, 'logs');
if ~exist(logdir,'dir'), mkdir(logdir); end
fname = fullfile(logdir, 'tuned_pid.txt');
fid = fopen(fname, 'w');
fprintf(fid, '%% autotune_pid (%s): 12 V, Td=%.0f ms, %d evals, J %.4f -> %.4f\n', ...
        method, Td*1e3, evals, J0, Jbest);
fprintf(fid, '#define PID_ATT_KP_PITCH          %.2ff\n', best(1));
fprintf(fid, '#define PID_ATT_KD_PITCH          %.2ff\n', best(2));
fprintf(fid, '#define PID_SPEED_KP              %.2ff\n', best(3));
fprintf(fid, '#define PID_SPEED_KD              %.2ff\n', best(4));
fprintf(fid, '#define PID_POS_KP_DISTANCE       %.2ff\n', best(5));
fprintf(fid, '#define PID_POS_KD_DISTANCE       %.3ff\n', best(6));
fprintf(fid, '#define PID_ATT_FF_SPEED          %.0ff   /* = base %.0f x %.3f */\n', ...
        base_ff*best(7), base_ff, best(7));
fprintf(fid, '#define MOTOR_DEADBAND_PWM        %.0ff\n', best(8));
fprintf(fid, '#define MOTOR_DEADBAND_SMOOTH_EPS %.0ff\n', best(9));
fprintf(fid, '#define PID_SPEED_MAX_PITCH_DEG   %.1ff\n', best(10));
fprintf(fid, '#define PID_DELAY_COMP_S          %.3ff\n', best(11));
fprintf(fid, '#define PID_YAW_KP                %.2ff\n', xy(1));
fprintf(fid, '#define PID_YAW_KI                %.2ff\n', xy(2));
fprintf(fid, '#define PID_YAW_ANGLE_KP          %.2ff\n', xy(3));
fprintf(fid, '%% baseline: '); fprintf(fid, '%.4g ', x0); fprintf(fid, '/ %.4g', xy_start);
fprintf(fid, '\n');
fclose(fid);
fprintf('\n written: %s\n', fname);
end

% ======================= local helpers =======================
function P = apply_x(x, P0, base_ff)
% 把优化向量映射回模型参数（与固件宏一一对应）
P = P0;
P.kp_pitch     = x(1);
P.kd_pitch     = x(2);
P.kp_speed     = x(3);
P.kd_speed     = x(4);
P.kp_pos       = x(5);
P.kd_pos       = x(6);
P.ff_speed     = base_ff * x(7);
P.comp_pwm     = x(8);
P.dead_eps     = x(9);
P.max_pitch    = x(10);
P.t_delay_comp = x(11);
end

function J = total_cost(x, api, P0, D, Td, base_ff, cases, W)
P = apply_x(x, P0, base_ff);
J = 0;
for c = 1:numel(cases)
    R = run_case(x, api, P0, D, Td, base_ff, cases{c}, false);   % 调参时无噪声
    J = J + W.(cases{c}) * case_cost(R, cases{c}, P);
end
end

function R = run_case(x, api, P0, D, Td, base_ff, which, noisy)
P  = apply_x(x, P0, base_ff);
Kp = x(1) * 180/pi;          % sim_balance 内部用 rad
Kd = x(2) * 180/pi;
kps = P.kp_speed; kpp = P.kp_pos;
if noisy
    d = struct('noise', [0.15*pi/180, 1.0*pi/180]);
else
    d = struct();
end
switch which
    case 'stand'
        R = api.sim(P, D, Kp, Kd, Td, 5.0, 0.0, 'position', kps, kpp, 0.0, 3.0, true, d);
    case 'step'
        R = api.sim(P, D, Kp, Kd, Td, 0.0, 0.0, 'position', kps, kpp, 0.30, 4.0, true, d);
    case 'speed'
        R = api.sim(P, D, Kp, Kd, Td, 0.0, 0.0, 'speed',   kps, kpp, 0.40, 3.0, true, d);
    case 'push'
        d.push = [0.0 0.15 1.5];
        R = api.sim(P, D, Kp, Kd, Td, 0.0, 0.0, 'position', kps, kpp, 0.0, 4.0, true, d);
    case 'bias'
        d.bias = 0.4;
        R = api.sim(P, D, Kp, Kd, Td, 0.0, 0.0, 'position', kps, kpp, 0.0, 5.0, true, d);
    otherwise
        error('unknown case %s', which);
end
end

function J = yaw_cost(z, api, D, Td, taus)
% 偏航：速率环 PI + 角度环 P，对 tau_yaw = 50/80/150 ms 取平均
Y = api.design_yaw(D, 0.08, 2*pi*4);      % 只为取植物增益 Y.K
Y.kp = z(1) * 180/pi;                     % PWM/(deg/s) -> PWM/(rad/s)
Y.ki = z(2) * 180/pi;                     % PWM/deg    -> PWM/rad
J = 0;
for k = 1:numel(taus)
    tau = taus(k);
    Rr = api.sim_yaw(D, Y, tau, 45.0, 1.0, Td);
    Ra = api.sim_yaw_angle(D, Y, tau, 90.0, 1.5, Td, z(3), 180);
    Jr = (Rr.overshoot/10)^2 + (fin_or(Rr.rise,1.0)/0.15)^2 + (abs(Rr.w_end - 45)/3)^2;
    Ja = (Ra.overshoot/10)^2 + (fin_or(Ra.rise,2.0)/0.35)^2 + ...
         (abs(Ra.a_end - 90)/0.5)^2 + 0.3*(Ra.w_peak/180)^2;   % 别总用满角速度
    J  = J + 0.5*Jr + 0.5*Ja;
end
J = J / numel(taus);
end

function v = fin_or(v, fallback)
if ~isfinite(v), v = fallback; end
end

function J = case_cost(R, which, P)
if R.max_tilt > 20, J = 100; return; end
switch which
    case 'stand'
        J = (R.max_tilt/6)^2 + (R.max_x/0.06)^2 + (R.settle/0.6)^2 + (abs(R.x_end)/0.015)^2;
    case 'step'
        J = (R.overshoot/4)^2 + (R.rise/0.7)^2 + (abs(R.x_end-0.30)/0.008)^2;
    case 'speed'
        J = (R.overshoot/6)^2 + (R.rise/0.35)^2 + (abs(R.v_end-0.40)/0.01)^2;
    case 'push'
        J = (R.max_tilt/10)^2 + (R.max_x/0.10)^2 + (abs(R.x_end)/0.015)^2;
    case 'bias'
        J = (abs(R.x_end)/0.10)^2;
    otherwise
        J = 0;
end
if J > 25, J = 25; end
if R.peak_u > 0.97*P.u_max, J = J + 3; end
end

function [v, nm] = case_metrics(R, which)
switch which
    case 'stand'
        v  = [R.max_tilt, R.max_x*100, R.x_end*100, R.settle];
        nm = {'max|tilt| [deg]','max|x| [cm]','x@3s [cm]','settle [s]'};
    case 'step'
        v  = [R.overshoot, R.rise, (R.x_end-0.30)*100];
        nm = {'overshoot [%]','rise [s]','err@4s [cm]'};
    case 'speed'
        v  = [R.overshoot, R.rise, R.v_end];
        nm = {'overshoot [%]','rise [s]','v_end [m/s]'};
    case 'push'
        v  = [R.max_tilt, R.max_x*100, R.x_end*100];
        nm = {'max|tilt| [deg]','max|x| [cm]','x@4s [cm]'};
    case 'bias'
        v  = [R.x_end*100, R.max_tilt];
        nm = {'x@5s [cm]','max|tilt| [deg]'};
    otherwise
        v = 0; nm = {''};
end
end
