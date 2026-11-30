function lpf_study
%LPF_STUDY  扫"编码器速度一阶低通"的截止频率：平滑度 vs 动态代价
%   注意：**陀螺仪不滤波**，这里只改速度测量通道。
%   指标：
%     v_rms  : 低速巡航时 |v_meas - v_true| 的 RMS（mm/s）——测"测得准不准/抖不抖"
%     th_rms : 同工况下目标倾角的 RMS 抖动（deg）
%     rise/ovs: 0->0.40 m/s 阶跃的上升/超调（用真实速度）
%     x_err  : 0.30 m 位置阶跃的稳态误差（cm）；>5 cm 视为失稳
api = balance_model('api');
P0  = api.params(12.0);
D   = api.derive(P0);
Td  = P0.Td_imu;

fcs = [0 8 10 12 15 20 25 30 40];
fprintf('==============================================================================\n');
fprintf(' Encoder speed LPF sweep (T=%.0f ms, LSB=%.2f mm/s, gyro NOT filtered)\n', ...
        P0.T_mid*1e3, P0.enc_lsb*1000);
fprintf(' %5s %6s %7s %8s %8s %7s %7s %7s %6s\n', ...
        'fc','alpha','delay','v_rms','th_rms','rise','ovs','x_err','状态');
fprintf(' %5s %6s %7s %8s %8s %7s %7s %7s %6s\n', ...
        'Hz','-','ms','mm/s','deg','s','%','cm','');
fprintf('------------------------------------------------------------------------------\n');

rows = zeros(numel(fcs), 8);
for k = 1:numel(fcs)
    fc = fcs(k);
    P = P0;
    P.spd_lpf_hz = fc;
    if fc > 0
        P.spd_lpf_alpha = 1 - exp(-2*pi*fc*P.T_mid);
    else
        P.spd_lpf_alpha = 1;            % 不滤波
    end
    Kp = P.kp_pitch * 180/pi;
    Kd = P.kd_pitch * 180/pi;

    % (1) 低速 150 mm/s 巡航（量化占 5%）：测测量误差与目标抖动
    R1 = api.sim(P,D,Kp,Kd,Td, 0,0,'speed', P.kp_speed,P.kp_pos, 0.15, 8.0, true, []);
    i1 = find(R1.t >= 6.0, 1);
    e_v  = R1.v_meas(i1:end) - R1.v(i1:end);
    v_rms = sqrt(mean(e_v.^2))*1000;
    th_rms = sqrt(mean((R1.th(i1:end) - mean(R1.th(i1:end))).^2));

    % (2) 速度阶跃 0 -> 0.40 m/s：上升/超调（真实速度）
    R2 = api.sim(P,D,Kp,Kd,Td, 0,0,'speed', P.kp_speed,P.kp_pos, 0.40, 3.0, true, []);

    % (3) 位置阶跃 0.30 m：稳态误差（同时看是否失稳）
    R3 = api.sim(P,D,Kp,Kd,Td, 0,0,'position', P.kp_speed,P.kp_pos, 0.30, 4.0, true, []);

    delay_ms = 0;
    if fc > 0, delay_ms = 1000/(2*pi*fc); end
    xerr = (R3.x_end - 0.30)*100;
    st = 'ok';
    if abs(xerr) > 5, st = '**失稳**'; end

    rows(k,:) = [fc, P.spd_lpf_alpha, delay_ms, v_rms, th_rms, R2.rise, R2.overshoot, xerr];
    fprintf(' %5.0f %6.2f %7.1f %8.2f %8.3f %7.3f %7.1f %7.2f %6s\n', rows(k,:), st);
end

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
logdir = fullfile(here,'logs');
if ~exist(logdir,'dir'), mkdir(logdir); end
fid = fopen(fullfile(logdir,'lpf_study.txt'),'w');
fprintf(fid, 'fc_Hz alpha delay_ms v_rms_mmps th_rms_deg rise_s overshoot_pct err_cm\n');
fprintf(fid, '%.0f %.3f %.1f %.2f %.3f %.3f %.1f %.2f\n', rows');
fclose(fid);
fprintf('\n written: %s\n', fullfile(logdir,'lpf_study.txt'));
end

