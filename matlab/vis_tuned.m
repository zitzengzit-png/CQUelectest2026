function vis_tuned
%VIS_TUNED  用 autotune_pid 的结果（14 个参数）重跑仿真并做对比可视化
%   读取 logs/tuned_pid.txt 的 **#define 值**（现固件）与 **% baseline 行**（上一版），
%   不写死任何参数。输出（matlab/logs/，git 忽略）：
%     tuned_compare.png   4 个工况的"上一版 vs 现固件"曲线
%     tuned_summary.png   关键指标条形对比（含数值）
%     tuned_strobe.png    现固件的 0.30 m 阶跃频闪 + pitch/速度
%     tuned_anim.gif      现固件的 0.30 m 阶跃动画
%   用法：先 autotune_pid，再 vis_tuned
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
logdir = fullfile(here, 'logs');
fpar = fullfile(logdir, 'tuned_pid.txt');
if ~exist(fpar, 'file')
    error('run autotune_pid first (missing %s)', fpar);
end
T   = read_tuned(fpar);
api = balance_model('api');
P0  = api.params(12.0);
P   = apply_abs(P0, T);                 % 现固件（14 参数）
Pb  = apply_vec(P0, T.base, P0.ff_speed);   % 上一版固件（baseline 行）
D   = api.derive(P);
Td  = P.Td_imu;
noise = struct('noise', [0.15*pi/180, 1.0*pi/180]);

fprintf('tuned   : kp=%.1f kd=%.2f kps=%.1f kds=%.2f kpp=%.2f kdp=%.3f\n', ...
        P.kp_pitch, P.kd_pitch, P.kp_speed, P.kd_speed, P.kp_pos, P.kd_pos);
fprintf('          comp=%.0f eps=%.0f maxpitch=%.1f delay=%.4f | yaw kp=%.1f ki=%.1f ang=%.2f\n', ...
        P.comp_pwm, P.dead_eps, P.max_pitch, P.t_delay_comp, P.kp_yaw, P.ki_yaw, P.kp_angle);
fprintf('baseline: kp=%.1f kd=%.2f kps=%.1f kds=%.2f kpp=%.2f kdp=%.3f\n', ...
        Pb.kp_pitch, Pb.kd_pitch, Pb.kp_speed, Pb.kd_speed, Pb.kp_pos, Pb.kd_pos);

% ---- 仿真（同一噪声种子，公平对比）----
S.step_t = sim_case(api,P, D,Td,'step', [], 'tuned');
S.step_b = sim_case(api,Pb,D,Td,'step', [], 'base');
S.v_t    = sim_case(api,P, D,Td,'speed',[], 'tuned');
S.v_b    = sim_case(api,Pb,D,Td,'speed',[], 'base');
S.stand  = sim_case(api,P, D,Td,'stand',[], 'tuned');
S.stand_b= sim_case(api,Pb,D,Td,'stand',[], 'base');
S.push_t = sim_case(api,P, D,Td,'push', [0.0 0.15 1.5], 'tuned');
S.push_b = sim_case(api,Pb,D,Td,'push', [0.0 0.15 1.5], 'base');
S.bias_t = sim_case(api,P, D,Td,'bias', [], 'tuned');
S.bias_b = sim_case(api,Pb,D,Td,'bias', [], 'base');
S.yt = sim_yaw_case(api,P, D,Td);
S.yb = sim_yaw_case(api,Pb,D,Td);
S.P = P; S.Pb = Pb; S.T = T;
save(fullfile(logdir,'balance_model_tuned.mat'), '-struct', 'S');

fprintf(' step : rise %.2f -> %.2f s | overshoot %.1f -> %.1f %% | err %.2f -> %.2f cm\n', ...
        S.step_b.rise, S.step_t.rise, S.step_b.overshoot, S.step_t.overshoot, ...
        (S.step_b.x_end-0.30)*100, (S.step_t.x_end-0.30)*100);
fprintf(' speed: overshoot %.1f -> %.1f %% | v_end %.3f -> %.3f m/s\n', ...
        S.v_b.overshoot, S.v_t.overshoot, S.v_b.v_end, S.v_t.v_end);
fprintf(' push : max|x| %.2f -> %.2f cm | x@4s %.2f -> %.2f cm\n', ...
        S.push_b.max_x*100, S.push_t.max_x*100, S.push_b.x_end*100, S.push_t.x_end*100);
fprintf(' bias : x@5s %.1f -> %.1f cm\n', S.bias_b.x_end*100, S.bias_t.x_end*100);
fprintf(' yaw  : 90deg rise %.2f -> %.2f s | overshoot %.1f -> %.1f %%\n', ...
        S.yb.rise, S.yt.rise, S.yb.overshoot, S.yt.overshoot);

draw_compare(S, logdir);
draw_summary(S, logdir);
draw_strobe(S, logdir);
draw_gif(S, logdir);
end

% ======================= local helpers =======================
function R = sim_case(api, P, D, Td, which, push, tag)
d = struct('noise', [0.15*pi/180, 1.0*pi/180]);
Kp = P.kp_pitch * 180/pi;
Kd = P.kd_pitch * 180/pi;
rng(1);                                  % 同一噪声序列，公平对比
switch which
    case 'stand'
        R = api.sim(P,D,Kp,Kd,Td, 5.0,0.0,'position',P.kp_speed,P.kp_pos, 0.0, 3.0, true, d);
    case 'step'
        R = api.sim(P,D,Kp,Kd,Td, 0.0,0.0,'position',P.kp_speed,P.kp_pos, 0.30, 4.0, true, d);
    case 'speed'
        R = api.sim(P,D,Kp,Kd,Td, 0.0,0.0,'speed',   P.kp_speed,P.kp_pos, 0.40, 2.5, true, d);
    case 'push'
        if ~isempty(push), d.push = push; end
        R = api.sim(P,D,Kp,Kd,Td, 0.0,0.0,'position',P.kp_speed,P.kp_pos, 0.0, 4.0, true, d);
    case 'bias'
        d.bias = 0.4;
        R = api.sim(P,D,Kp,Kd,Td, 0.0,0.0,'position',P.kp_speed,P.kp_pos, 0.0, 5.0, true, d);
    otherwise
        error('unknown case %s (%s)', which, tag);
end
end

function R = sim_yaw_case(api, P, D, Td)
Y = api.design_yaw(D, 0.08, 2*pi*4);
Y.kp = P.kp_yaw*180/pi;
Y.ki = P.ki_yaw*180/pi;
R  = api.sim_yaw_angle(D, Y, 0.08, 90.0, 1.5, Td, P.kp_angle, 180);
end

function T = read_tuned(f)
txt = fileread(f);
T.kp_pitch  = getdef(txt,'PID_ATT_KP_PITCH');
T.kd_pitch  = getdef(txt,'PID_ATT_KD_PITCH');
T.kp_speed  = getdef(txt,'PID_SPEED_KP');
T.kd_speed  = getdef(txt,'PID_SPEED_KD');
T.kp_pos    = getdef(txt,'PID_POS_KP_DISTANCE');
T.kd_pos    = getdef(txt,'PID_POS_KD_DISTANCE');
T.ff_speed  = getdef(txt,'PID_ATT_FF_SPEED');
T.comp_pwm  = getdef(txt,'MOTOR_DEADBAND_PWM');
T.dead_eps  = getdef(txt,'MOTOR_DEADBAND_SMOOTH_EPS');
T.max_pitch = getdef(txt,'PID_SPEED_MAX_PITCH_DEG');
T.t_delay_comp = getdef(txt,'PID_DELAY_COMP_S');
T.kp_yaw    = getdef(txt,'PID_YAW_KP');
T.ki_yaw    = getdef(txt,'PID_YAW_KI');
T.kp_angle  = getdef(txt,'PID_YAW_ANGLE_KP');
tok = regexp(txt, '% baseline:([^\n]*)', 'tokens', 'once');
B = [];
if ~isempty(tok)
    B = str2double(regexp(tok{1}, '-?\d+\.?\d*', 'match'));
end
if numel(B) == 14
    T.base = B;
else
    warning('tuned_pid.txt 里没有合法的 baseline 行，用上一版固件默认值');
    T.base = [149 10.3 12 0 1.44 0 1 170 20 10 0.01 18.5 230 3.0];
end
end

function v = getdef(txt, name)
tok = regexp(txt, ['#define\s+' name '\s+([-+0-9.eE]+)'], 'tokens', 'once');
if isempty(tok)
    warning('missing %s in tuned_pid.txt', name);
    v = NaN;
else
    v = str2double(tok{1});
end
end

function P = apply_abs(P0, T)
P = P0;
P.kp_pitch = T.kp_pitch;  P.kd_pitch = T.kd_pitch;
P.kp_speed = T.kp_speed;  P.kd_speed = T.kd_speed;
P.kp_pos   = T.kp_pos;    P.kd_pos   = T.kd_pos;
P.ff_speed = T.ff_speed;
P.comp_pwm = T.comp_pwm;  P.dead_eps = T.dead_eps;
P.max_pitch = T.max_pitch; P.t_delay_comp = T.t_delay_comp;
P.kp_yaw = T.kp_yaw; P.ki_yaw = T.ki_yaw; P.kp_angle = T.kp_angle;
end

function P = apply_vec(P0, v, base_ff)
% baseline 向量顺序与 autotune 的 x 一致（ff 是倍率）
P = P0;
P.kp_pitch = v(1);  P.kd_pitch = v(2);
P.kp_speed = v(3);  P.kd_speed = v(4);
P.kp_pos   = v(5);  P.kd_pos   = v(6);
P.ff_speed = base_ff * v(7);
P.comp_pwm = v(8);  P.dead_eps = v(9);  P.max_pitch = v(10); P.t_delay_comp = v(11);
P.kp_yaw = v(12);  P.ki_yaw = v(13);  P.kp_angle = v(14);
end

function draw_compare(S, logdir)
P = S.P; Pb = S.Pb;
cg = [0.62 0.62 0.62];      % 上一版=灰
f  = figure('Visible','off','Position',[50 50 1120 880],'Color','w');

ax = subplot(2,2,1); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax, S.step_b.t, S.step_b.th, '-', 'Color', cg, 'LineWidth', 1.3);
plot(ax, S.step_t.t, S.step_t.th, 'b-', 'LineWidth', 1.8);
xlabel(ax,'t [s]'); ylabel(ax,'pitch [deg]');
title(ax, sprintf('0.30 m step - pitch   rise %.2f -> %.2f s', S.step_b.rise, S.step_t.rise));
legend(ax, {sprintf('上一版 (kp=%.0f kd=%.1f kpp=%.2f)', Pb.kp_pitch, Pb.kd_pitch, Pb.kp_pos), ...
            sprintf('现固件 (kp=%.0f kd=%.1f kpp=%.2f)', P.kp_pitch, P.kd_pitch, P.kp_pos)}, ...
       'Location','northeast');

ax = subplot(2,2,2); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax, [0 S.step_t.t(end)], [30 30], 'k--');
plot(ax, S.step_b.t, S.step_b.x*100, '-', 'Color', cg, 'LineWidth', 1.3);
plot(ax, S.step_t.t, S.step_t.x*100, 'r-', 'LineWidth', 1.8);
xlabel(ax,'t [s]'); ylabel(ax,'x [cm]');
title(ax, sprintf('position: overshoot %.1f -> %.1f %%, err %.2f -> %.2f cm', ...
      S.step_b.overshoot, S.step_t.overshoot, ...
      (S.step_b.x_end-0.30)*100, (S.step_t.x_end-0.30)*100));

ax = subplot(2,2,3); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax, [0 S.v_t.t(end)], [400 400], 'k--');
plot(ax, S.v_b.t, S.v_b.v*1000, '-', 'Color', cg, 'LineWidth', 1.3);
plot(ax, S.v_t.t, S.v_t.v*1000, 'r-', 'LineWidth', 1.8);
xlabel(ax,'t [s]'); ylabel(ax,'v [mm/s]');
title(ax, sprintf('0 -> 0.40 m/s: overshoot %.1f -> %.1f %%', ...
      S.v_b.overshoot, S.v_t.overshoot));

ax = subplot(2,2,4); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
hp = patch(ax, [0 S.push_t.t(end) S.push_t.t(end) 0], [-15 -15 15 15], ...
           [0.85 0.93 0.85], 'EdgeColor','none', 'FaceAlpha', 0.7);
uistack(hp,'bottom');
plot(ax, S.push_b.t, S.push_b.x*100, '-', 'Color', cg, 'LineWidth', 1.3);
plot(ax, S.push_t.t, S.push_t.x*100, 'r-', 'LineWidth', 1.8);
xlabel(ax,'t [s]'); ylabel(ax,'x [cm]');
title(ax, sprintf('1.5 N / 0.15 s push: max|x| %.1f -> %.1f cm', ...
      S.push_b.max_x*100, S.push_t.max_x*100));

exportgraphics(f, fullfile(logdir,'tuned_compare.png'), 'Resolution', 140);
close(f);
fprintf('written: %s\n', fullfile(logdir,'tuned_compare.png'));
end

function draw_summary(S, logdir)
lbl = {'step rise [s]','step overshoot [%]','speed overshoot [%]', ...
       'push max|x| [cm]','slope offset [cm]','yaw 90deg rise [s]'};
Mb = [S.step_b.rise, S.step_b.overshoot, S.v_b.overshoot, ...
      S.push_b.max_x*100, abs(S.bias_b.x_end)*100, S.yb.rise];
Mt = [S.step_t.rise, S.step_t.overshoot, S.v_t.overshoot, ...
      S.push_t.max_x*100, abs(S.bias_t.x_end)*100, S.yt.rise];
M  = [Mb(:), Mt(:)];

f = figure('Visible','off','Position',[60 60 980 620],'Color','w');
ax = axes(f);
b = barh(ax, M, 'grouped');
b(1).FaceColor = [0.65 0.65 0.65];
b(2).FaceColor = [0.20 0.45 0.75];
set(ax, 'YTickLabel', lbl, 'YDir', 'reverse');
grid(ax,'on'); xlabel(ax,'值（越小越好）');
title(ax,'上一版固件 vs 现固件（14 参数整定，带噪声）');
legend(ax, {'上一版','现固件'}, 'Location','southeast');
for i = 1:size(M,1)
    for j = 1:2
        x = M(i,j);
        if isfinite(x)
            text(ax, x, i + (j-1.5)*0.22, sprintf(' %.2f', x), ...
                 'FontSize', 9, 'VerticalAlignment', 'middle');
        end
    end
end
xlim(ax, [0, max(M(isfinite(M)))*1.25 + 1e-6]);
exportgraphics(f, fullfile(logdir,'tuned_summary.png'), 'Resolution', 140);
close(f);
fprintf('written: %s\n', fullfile(logdir,'tuned_summary.png'));
end

function draw_strobe(S, logdir)
sim = S.step_t; P = S.P;
t = sim.t(:); th = sim.th(:)*pi/180; x = sim.x(:); v = sim.v(:);
kend = find(t <= 2.6, 1, 'last');
if isempty(kend), kend = numel(t); end

f  = figure('Visible','off','Position',[60 60 1020 820],'Color','w');
ax1 = subplot(3,1,[1 2]); hold(ax1,'on'); box(ax1,'on'); grid(ax1,'on');
idx = unique(round(linspace(1, kend, 9)));
blue = [0.80 0.86 0.93; 0.68 0.77 0.88; 0.56 0.68 0.83; 0.44 0.59 0.77;
        0.34 0.50 0.70; 0.26 0.41 0.62; 0.20 0.33 0.54; 0.14 0.26 0.46; 0.09 0.18 0.36];
for q = 1:numel(idx)
    k = idx(q);
    bm_draw_car(ax1, P, x(k), th(k), blue(min(q,size(blue,1)),:), false);
end
plot(ax1, x(1:kend) + P.l*sin(th(1:kend)), P.R + P.l*cos(th(1:kend)), '-', ...
     'Color', [0.85 0.2 0.2 0.6], 'LineWidth', 1.2);
bm_draw_car(ax1, P, x(kend), th(kend), [0.09 0.18 0.36], true);
title(ax1, sprintf(['现固件（14 参数）: kp=%.0f kd=%.1f kps=%.1f kpp=%.2f   ' ...
      'POSITION 0 -> %.2f m'], P.kp_pitch, P.kd_pitch, P.kp_speed, P.kp_pos, max(x)));
xlabel(ax1,'x [m]'); ylabel(ax1,'y [m]');
axis(ax1,'equal');
xlim(ax1, [min(x)-0.06, max(x)+0.10]);
ylim(ax1, [0 0.24]);

ax2 = subplot(3,1,3); hold(ax2,'on'); grid(ax2,'on'); box(ax2,'on');
yyaxis(ax2,'left');  plot(ax2, t, sim.th, 'b-', 'LineWidth', 1.4); ylabel(ax2,'pitch [deg]');
yyaxis(ax2,'right'); plot(ax2, t, v*1000, 'r-', 'LineWidth', 1.2); ylabel(ax2,'v [mm/s]');
xlabel(ax2,'t [s]');
title(ax2, 'pitch (blue, left) and forward speed (red, right)');

exportgraphics(f, fullfile(logdir,'tuned_strobe.png'), 'Resolution', 140);
close(f);
fprintf('written: %s\n', fullfile(logdir,'tuned_strobe.png'));
end

function draw_gif(S, logdir)
sim = S.step_t; P = S.P;
t = sim.t(:); th = sim.th(:)*pi/180; x = sim.x(:);
gif = fullfile(logdir,'tuned_anim.gif');
if exist(gif,'file'), delete(gif); end
frames = 1:50:numel(t);              % 50 ms/帧
f2 = figure('Visible','off','Position',[80 80 900 400],'Color','w');
for q = 1:numel(frames)
    k = frames(q);
    clf(f2);
    ax = axes(f2); hold(ax,'on'); box(ax,'on');
    plot(ax, [x(k)-1.2, x(k)+1.2], [0 0], 'k-', 'LineWidth', 2);
    plot(ax, x(1:k) + P.l*sin(th(1:k)), P.R + P.l*cos(th(1:k)), '-', ...
         'Color', [0.85 0.10 0.10 0.75], 'LineWidth', 1.6);
    bm_draw_car(ax, P, x(k), th(k), [0.10 0.30 0.55], true);
    axis(ax,'equal');
    xlim(ax, [x(k)-0.18, x(k)+0.30]);
    ylim(ax, [0 0.22]);
    title(ax, sprintf('14 参数整定  t=%.2f s   pitch=%+.1f deg   v=%.0f mm/s   x=%.2f m', ...
          t(k), sim.th(k), sim.v(k)*1000, x(k)), 'FontSize', 11);
    xlabel(ax,'x [m]');
    exportgraphics(f2, gif, 'Append', q>1, 'Resolution', 90);
end
close(f2);
fprintf('written: %s\n', gif);
end
