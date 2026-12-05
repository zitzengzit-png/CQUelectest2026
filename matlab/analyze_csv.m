function analyze_csv(fname)
%ANALYZE_CSV  分析 WirelessTuneUI 导出的姿态 CSV：波形 + 指标 + 诊断
%
%   用法：
%     analyze_csv                 % 弹框选择 CSV（默认 matlab/logs）
%     analyze_csv('xxx.csv')
%
%   输出：
%     1) 一张 5 面板图（pitch / speed / PWM / 频谱 / 阶跃放大）
%     2) 控制台指标表
%     3) 依据 datasheet/调参指南.pdf 的"症状 → 原因"结论
%     4) 同目录 PNG：<csv 名>_analysis.png
%
%   列名按 WirelessTuneUI 的 autoHeader()，缺失的列自动跳过（老日志也能读）。

if nargin < 1 || isempty(fname)
    d = fullfile(fileparts(mfilename('fullpath')), 'logs');
    if ~exist(d, 'dir'), d = pwd; end
    [f, p] = uigetfile({'*.csv', 'CSV 日志'}, '选择遥测 CSV', [d filesep]);
    if isequal(f, 0), return; end
    fname = fullfile(p, f);
end

T = readtable(fname, 'VariableNamingRule', 'preserve');
c = @(nm) pick(T, nm);

t   = c('timestamp_ms') / 1000;
tp  = c('target_pitch_deg');
ap  = c('actual_pitch_deg');
ts_ = c('target_speed_mm_s');
as_ = c('actual_speed_mm_s');
uL  = c('output_left_pwm');
uR  = c('output_right_pwm');
ty  = c('target_yaw_deg');
ay  = c('actual_yaw_deg');
pr  = c('actual_pitch_rate_dps');

t = t - t(1);
n = numel(t);
dt = median(diff(t));
if ~isfinite(dt) || dt <= 0, error('时间列无效'); end
fs = 1 / dt;

% ---------------- 基本量 ----------------
uc = []; ud = [];
if ~isempty(uL) && ~isempty(uR)
    uc = (uL + uR) / 2;      % 共模（平衡）
    ud = (uR - uL) / 2;      % 差模（转向）
end

fprintf('\n================ CSV 分析（客观指标，不做判断） ================\n');
fprintf(' 文件 : %s\n', fname);

pf = @(nm, v, u) fprintf('  %-30s %12.4g  %s\n', nm, v, u);
ph = @(s) fprintf('\n--- %s ---\n', s);

% ---------------- 通用 ----------------
ph('采样');
pf('样本数', n, '-');
pf('时长', t(end), 's');
pf('采样率', fs, 'Hz');
pf('dt', dt*1e3, 'ms');

% ---------------- 俯仰 ----------------
still = true(size(t));
if ~isempty(as_) && ~isempty(ts_)
    still = (abs(ts_) < 5) & (abs(as_) < 5);
end
if ~isempty(ap)
    e = ap - tp;
    ph('俯仰（全程）');
    pf('mean', mean(ap), 'deg');
    pf('std', std(ap), 'deg');
    pf('RMS', rms(ap), 'deg');
    pf('峰峰值 p-p', max(ap)-min(ap), 'deg');
    pf('max|实际|', max(abs(ap)), 'deg');
    pf('误差 mean', mean(e), 'deg');
    pf('误差 std', std(e), 'deg');
    pf('误差 RMS', rms(e), 'deg');
    pf('误差 |e| P95', pctl(abs(e), 95), 'deg');
    pf('误差 max|e|', max(abs(e)), 'deg');
    if any(still)
        pf('静止段误差均值', mean(e(still)), 'deg');
    end
end

% ---------------- 速度 ----------------
if ~isempty(as_) && ~isempty(ts_)
    ev = as_ - ts_;
    ph('速度（全程）');
    pf('实际 mean', mean(as_), 'mm/s');
    pf('实际 std', std(as_), 'mm/s');
    pf('误差 mean', mean(ev), 'mm/s');
    pf('误差 std', std(ev), 'mm/s');
    pf('误差 RMS', rms(ev), 'mm/s');
    pf('误差 |e| P95', pctl(abs(ev), 95), 'mm/s');
    [lg, cm] = xc_lag(ts_, as_, dt);
    pf('目标->实际互相关滞后', lg*1e3, 'ms');
    pf('互相关峰值(归一)', cm, '-');
end

% ---------------- 航向 ----------------
if ~isempty(ty) && ~isempty(ay)
    ey = ay - ty;
    ph('航向（全程）');
    pf('误差 RMS', rms(ey), 'deg');
    pf('误差 |e| P95', pctl(abs(ey), 95), 'deg');
end

% ---------------- PWM ----------------
if ~isempty(uc)
    sat_c  = mean(abs(uc) > 0.95*4199) * 100;
    sat_d  = mean(abs(ud) > 0.95*2100) * 100;
    tv_tot = sum(abs(diff(uc)));
    mv     = abs(as_) > 10;
    if any(mv)
        db_occ = mean(abs(uc(mv)) < 240 & abs(uc(mv)) > 0) * 100;
    else
        db_occ = NaN;
    end
    ph('PWM（全程）');
    pf('共模 mean', mean(uc), 'counts');
    pf('共模 std', std(uc), 'counts');
    pf('共模 RMS', rms(uc), 'counts');
    pf('共模总变差 TV', tv_tot, 'counts');
    pf('共模 TV/s', tv_tot/t(end), 'counts/s');
    pf('共模饱和占比(>95%)', sat_c, '%');
    pf('差模 RMS', rms(ud), 'counts');
    pf('差模饱和占比(>95%)', sat_d, '%');
    pf('死区驻留(运动中)', db_occ, '%');
    pf('max|共模|', max(abs(uc)), 'counts');
    pf('执行器工作量 ∫|u|dt', sum(abs(uc))*dt, 'counts·s');
end

% ---------------- 频域（俯仰） ----------------
if ~isempty(ap)
    [f0, a0, cen, e_lo, e_hi, H] = spec_stats(ap, fs, [0.3 20], [0.5 3], [8 15]);
    ph('频域（俯仰, 0.3-20 Hz）');
    pf('主频', f0, 'Hz');
    pf('主频幅值', a0, 'deg');
    pf('谱质心', cen, 'Hz');
    pf('0.5-3 Hz 能量占比', e_lo, '%');
    pf('8-15 Hz 能量占比', e_hi, '%');
    pf('归一化谱熵', H, '-');
end

% ---------------- 阶跃（性能指标） ----------------
if ~isempty(tp) && ~isempty(ap)
    st = detect_step(tp, dt);
    if isempty(st)
        fprintf('\n--- 阶跃响应 ---\n  未检测到目标阶跃\n');
    else
        S = step_stats(tp, ap, uc, st, dt, n);
        ph(sprintf('阶跃响应（t=%.2f s，%.2f -> %.2f deg）', t(st), tp(max(st-1,1)), tp(st)));
        pf('上升 10-90%', S.rise, 's');
        pf('峰值时间', S.tp, 's');
        pf('超调', S.ovs, '%');
        pf('稳定时间 2% 带', S.ts2, 's');
        pf('稳定时间 5% 带', S.ts5, 's');
        pf('稳态误差', S.ess, 'deg');
        pf('IAE (0-3 s)', S.iae, 'deg·s');
        pf('ISE (0-3 s)', S.ise, 'deg^2·s');
        pf('ITAE (0-3 s)', S.itae, 'deg·s^2');
        pf('控制量总变差 TV', S.tvu, 'counts');
        pf('max|控制量|', S.umax, 'counts');
    end
end

% ---------------- 一致性 ----------------
if ~isempty(pr) && ~isempty(ap)
    dap = [0; diff(ap)] / dt;
    cc = NaN;
    if std(pr) > 0 && std(dap) > 0
        t2 = corrcoef(dap, pr); cc = t2(1,2);
    end
    [lg2, cm2] = xc_lag(dap, pr, dt);
    ph('一致性');
    pf('corr(d(pitch)/dt, pitch_rate)', cc, '-');
    pf('两者互相关滞后', lg2*1e3, 'ms');
    pf('互相关峰值(归一)', cm2, '-');
end

% ---------------- MPU6050 快路（可选列） ----------------
mr = c('mpu_pitch_rate_dps');
msc = c('mpu_status');

if ~isempty(mr) || ~isempty(msc)
    ph('MPU6050 快路');
end

if ~isempty(mr)
    pf('mean', mean(mr), 'deg/s');
    pf('std', std(mr), 'deg/s');
    pf('RMS', sqrt(mean(mr.^2)), 'deg/s');
    pf('p-p', max(mr) - min(mr), 'deg/s');
    pf('max|rate|', max(abs(mr)), 'deg/s');
end

if ~isempty(msc)
    msr = round(msc);
    pf('就绪占比 (bit0)', 100 * mean(bitand(msr, 1) ~= 0), '%');
    pf('外推有效占比 (bit1)', 100 * mean(bitand(msr, 2) ~= 0), '%');
    pf('状态取值个数', numel(unique(msr)), '-');
end

% 两路角速度对比：MPU（1 kHz）vs MS901M（250 Hz）
if ~isempty(mr) && ~isempty(pr) && (numel(mr) == numel(pr))
    dlt = mr - pr;
    pf('mean(MPU - MS)', mean(dlt), 'deg/s');
    pf('std(MPU - MS)', std(dlt), 'deg/s');

    k_slope = NaN;
    r2 = NaN;
    if std(pr) > 0
        pp = polyfit(pr, mr, 1);
        k_slope = pp(1);
        sst = sum((mr - mean(mr)).^2);
        if sst > 0
            r2 = 1 - sum((mr - polyval(pp, pr)).^2) / sst;
        end
    end
    pf('回归斜率 MPU/MS', k_slope, '-');
    pf('回归 R^2', r2, '-');

    if std(pr) > 0 && std(mr) > 0
        t3 = corrcoef(pr, mr);
        pf('corr(MS rate, MPU rate)', t3(1, 2), '-');
    end

    [lg3, cm3] = xc_lag(pr, mr, dt);
    pf('两路互相关滞后', lg3 * 1e3, 'ms');
    pf('互相关峰值(归一)', cm3, '-');
end

% ---------------- 图 ----------------
draw_report(t, tp, ap, ts_, as_, uc, ud, fs, logdir_of(fname), fname, pr);
end

% ======================= 局部函数 =======================
function v = pick(T, name)
idx = find(strcmpi(T.Properties.VariableNames, name), 1);
if isempty(idx)
    v = [];
else
    v = T{:, idx};
    v = v(:);
end
end

function d = logdir_of(fname)
d = fileparts(fname);
if isempty(d), d = pwd; end
end

function st = detect_step(x, dt)
% 找最大的一次目标跳变（|diff| > 0.8 deg 且为全局最大跳变的 50% 以上）
d = abs(diff(x));
if isempty(d) || max(d) < 0.8, st = []; return; end
[~, k] = max(d);
if d(k) < 0.5 * max(d), st = []; return; end
st = k + 1;
if st + round(0.2/dt) > numel(x), st = []; end
end

function S = step_stats(tp, y, u, k, dt, n)
% 阶跃响应性能指标（只算数值，不做判断）
S = struct('rise',NaN,'tp',NaN,'ovs',NaN,'ts2',NaN,'ts5',NaN,'ess',NaN, ...
           'iae',NaN,'ise',NaN,'itae',NaN,'tvu',NaN,'umax',NaN);
y0 = mean(y(max(1,k-10):k-1));
seg = y(k:min(n, k+round(3/dt)));          % 只看阶跃后 3 s
if numel(seg) < 5, return; end
y1 = mean(seg(max(1,end-round(0.3/dt)):end));   % 末端 0.3 s 均值作终值
dy = y1 - y0;
if abs(dy) < 1e-9, return; end

lo = y0 + 0.1*dy; hi = y0 + 0.9*dy;
i10 = find((seg - lo)*sign(dy) >= 0, 1);
i90 = find((seg - hi)*sign(dy) >= 0, 1);
if ~isempty(i10) && ~isempty(i90), S.rise = (i90 - i10)*dt; end

[~, imax] = max(sign(dy)*(seg - y0));
S.tp  = (imax - 1)*dt;
S.ovs = max(0, (sign(dy)*(seg(imax) - y0) - abs(dy)) / abs(dy) * 100);

% 稳定时间：先半秒滑动平均（压掉叠加摆动），再找最后一次越界；末端仍在振荡则 NaN
w  = max(1, round(0.5/dt));
sm = movmean(seg, w);
for band = [0.02 0.05]
    ie = find(abs(sm - y1) > band*abs(dy), 1, 'last');
    if isempty(ie), ts = 0; else, ts = max(0, (ie-1)*dt - 0.25); end
    tail = sm(max(1, end-round(1/dt)):end);
    if (max(tail) - min(tail)) > band*abs(dy), ts = NaN; end
    if band < 0.05, S.ts2 = ts; else, S.ts5 = ts; end
end

S.ess = y1 - tp(min(n, k));

tvec = (0:numel(seg)-1)' * dt;
e    = tp(min(n,k)) - seg;                 % 相对新目标的误差
S.iae  = sum(abs(e))*dt;
S.ise  = sum(e.^2)*dt;
S.itae = sum(tvec.*abs(e))*dt;
if ~isempty(u)
    uu = u(k:min(n, k+round(3/dt)));
    S.tvu  = sum(abs(diff(uu)));
    S.umax = max(abs(uu));
end
end

function [f0, a0, cen, e_lo, e_hi, H] = spec_stats(x, fs, band, band_lo, band_hi)
% 频谱统计：主频、主频幅值、谱质心、两个频段能量占比、归一化谱熵
x = x(:) - mean(x);
x = x .* hann(numel(x));
N = numel(x);
X = abs(fft(x)) * 2 / N;
f = (0:N-1)' * fs / N;
m = (f >= band(1)) & (f <= band(2));
Xm = X(m); fm = f(m);
[amp, k] = max(Xm);
f0 = fm(k); a0 = amp;
S = Xm.^2;
if sum(S) > 0
    cen = sum(fm.*S)/sum(S);
    p   = S / sum(S);
    p   = p(p > 0);
    H   = -sum(p.*log(p)) / log(numel(S));
else
    cen = NaN; H = NaN;
end
e_lo = 100 * sum(S(fm >= band_lo(1) & fm <= band_lo(2))) / max(sum(S), eps);
e_hi = 100 * sum(S(fm >= band_hi(1) & fm <= band_hi(2))) / max(sum(S), eps);
end

function v = pctl(x, p)
% 百分位数（不依赖 Statistics Toolbox）
x = sort(x(:));
if isempty(x), v = NaN; return; end
k = max(1, min(numel(x), round(p/100*numel(x))));
v = x(k);
end

function [lag_s, cmax] = xc_lag(a, b, dt)
% 互相关：返回使 corr(a,b) 最大的滞后（秒）与峰值
a = a(:) - mean(a); b = b(:) - mean(b);
if numel(a) ~= numel(b) || std(a) == 0 || std(b) == 0
    lag_s = NaN; cmax = NaN; return;
end
maxlag = min(round(2/dt), numel(a)-2);
[c, lags] = xcorr(a, b, maxlag, 'coeff');
[cmax, k] = max(c);
lag_s = lags(k) * dt;
end

function draw_report(t, tp, ap, ts_, as_, uc, ud, fs, outdir, fname, pr)
if nargin < 11, pr = []; end
f = figure('Visible','off','Position',[50 50 1120 900],'Color','w');

% (1) pitch
ax = subplot(3,2,1); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
if ~isempty(tp), plot(ax, t, tp, '--', 'Color',[0.55 0.55 0.55], 'LineWidth',1.2); end
if ~isempty(ap), plot(ax, t, ap, 'b-', 'LineWidth',1.4); end
xlabel(ax,'t [s]'); ylabel(ax,'pitch [deg]');
if ~isempty(pr)
    yyaxis(ax, 'right');
    plot(ax, t, pr, '-', 'Color', [0.85 0.45 0.10], 'LineWidth', 0.8);
    ylabel(ax, 'pitch rate [deg/s]');
    yyaxis(ax, 'left');
    title(ax,'俯仰(蓝=目标灰虚) + pitch rate(橙, 右轴)');
else
    title(ax,'俯仰：目标(灰虚线) vs 实际(蓝)');
end
if ~isempty(ap) && ~isempty(tp), legend(ax,{'target','actual'},'Location','best'); end

% (2) speed
ax = subplot(3,2,2); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
if ~isempty(ts_), plot(ax, t, ts_, '--', 'Color',[0.55 0.55 0.55], 'LineWidth',1.2); end
if ~isempty(as_), plot(ax, t, as_, 'r-', 'LineWidth',1.4); end
xlabel(ax,'t [s]'); ylabel(ax,'v [mm/s]');
title(ax,'速度：目标(灰虚线) vs 实际(红)');

% (3) PWM
ax = subplot(3,2,[3 4]); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
if ~isempty(uc)
    plot(ax, t, uc, 'b-', 'LineWidth',1.2, 'DisplayName','共模 (L+R)/2');
    plot(ax, t, ud, 'm-', 'LineWidth',1.0, 'DisplayName','差模 (R-L)/2');
    plot(ax, t,  4199*ones(size(t)), 'k:', 'HandleVisibility','off');
    plot(ax, t, -4199*ones(size(t)), 'k:', 'HandleVisibility','off');
    plot(ax, t,  240*ones(size(t)), ':', 'Color',[0.85 0.6 0.2], 'HandleVisibility','off');
    plot(ax, t, -240*ones(size(t)), ':', 'Color',[0.85 0.6 0.2], 'HandleVisibility','off');
    legend(ax,'Location','northeast');
end
xlabel(ax,'t [s]'); ylabel(ax,'PWM 计数');
title(ax,'PWM（黑点线=±4199 限幅，橙点线=±240 死区）');

% (4) spectrum
ax = subplot(3,2,5); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
if ~isempty(ap)
    x = ap - mean(ap);
    x = x .* hann(numel(x));
    N = numel(x);
    X = abs(fft(x))*2/N;
    fr = (0:N-1)'*fs/N;
    m = (fr>=0.3) & (fr<=20);
    plot(ax, fr(m), X(m), 'b-', 'LineWidth',1.3);
    [a0,k] = max(X(m)); ff = fr(m);
    plot(ax, ff(k), a0, 'ro', 'MarkerFaceColor','r');
    xlabel(ax,'Hz'); ylabel(ax,'|deg|');
    title(ax, sprintf('俯仰频谱（主频 %.1f Hz, %.2f deg）', ff(k), a0));
    xlim(ax,[0.3 20]);
end

% (5) step zoom
ax = subplot(3,2,6); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
st = [];
if ~isempty(tp), st = detect_step(tp, median(diff(t))); end
if isempty(st)
    text(ax, 0.05, 0.5, '未检测到目标阶跃', 'Units','normalized', 'FontSize', 11);
    axis(ax,'off');
else
    i0 = max(1, st - round(0.3/median(diff(t))));
    i1 = min(numel(t), st + round(1.5/median(diff(t))));
    plot(ax, t(i0:i1)-t(st), tp(i0:i1), '--', 'Color',[0.55 0.55 0.55], 'LineWidth',1.2);
    if ~isempty(ap), plot(ax, t(i0:i1)-t(st), ap(i0:i1), 'b-', 'LineWidth',1.6); end
    xlabel(ax,'t - t_{step} [s]'); ylabel(ax,'pitch [deg]');
    title(ax,'阶跃放大');
end

[~, base] = fileparts(fname);
sgtitle(base, 'Interpreter', 'none');
outpng = fullfile(outdir, [base '_analysis.png']);
try
    exportgraphics(f, outpng, 'Resolution', 130);
    fprintf('\n 图已保存: %s\n', outpng);
catch err
    fprintf('\n 图保存失败: %s\n', err.message);
end
close(f);
end
