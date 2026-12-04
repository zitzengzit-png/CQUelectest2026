function make_test_csv
%MAKE_TEST_CSV  造一份合成遥测 CSV（与 WirelessTuneUI 同列），用来验证 analyze_csv
fs = 50; t = (0:1/fs:20)'; n = numel(t);
ts_ms = round(t*1000);

tp  = zeros(n,1);  tp(t>=8) = 5;                      % 8 s 时给 5 deg 阶跃
ts_ = zeros(n,1);  ts_(t>=3 & t<15) = 150;            % 3~15 s 目标 150 mm/s
as_ = zeros(n,1);
as_(t>=3) = 150*(1-exp(-(t(t>=3)-3)/0.3));
as_(t>=15) = as_(find(t>=15,1)) * exp(-(t(t>=15)-15)/0.3);
as_ = as_ + 4*randn(n,1);

ap  = 1.2 ...                                          % 平衡角偏差（应被诊断出来）
    + 1.5*sin(2*pi*2*t) ...                            % 2 Hz 摆动（应被识别为主频）
    + 0.08*randn(n,1);
idx = t>=8;                                            % 阶跃响应（一阶 + 少量超调）
ap(idx) = ap(idx) + 5*(1 - exp(-(t(idx)-8)/0.15)) .* (1 + 0.05*sin(2*pi*4*(t(idx)-8)));

uL = 300*(ap - tp) + 40*randn(n,1);                    % 模拟共模
uL(round(0.30*n):round(0.33*n)) = 4199;                % 一段饱和
uR = -0.25*uL;
ty = zeros(n,1); ay = zeros(n,1); mode = ones(n,1);
pr = [0; diff(ap)]*fs + 0.5*randn(n,1);                % pitch rate（由俯仰微分生成）

T = table(ts_ms, zeros(n,1), ts_, as_, tp, ap, pr, ty, ay, uL, uR, ...
          zeros(n,1), ones(n,1), mode, ...
          pr + 0.3*randn(n,1), 3*ones(n,1), ...
    'VariableNames', {'timestamp_ms','target_distance_mm','target_speed_mm_s', ...
    'actual_speed_mm_s','target_pitch_deg','actual_pitch_deg','actual_pitch_rate_dps', ...
    'target_yaw_deg','actual_yaw_deg','output_left_pwm','output_right_pwm', ...
    'param_status','param_version','mode', ...
    'mpu_pitch_rate_dps','mpu_status'});
out = fullfile(fileparts(mfilename('fullpath')), 'logs', 'test_log.csv');
if ~exist(fileparts(out),'dir'), mkdir(fileparts(out)); end
writetable(T, out);
fprintf('written: %s (%d rows)\n', out, height(T));
analyze_csv(out);
end
