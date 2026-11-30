function pwm_curve
%PWM_CURVE  25GA370 的"占空比 -> 转矩/转速"曲线（平均电压模型）+ 一致性检查
%   数据来源：GA25-370BMQ 手册 V1.0（12 V、170 rpm、3.3 kg·cm、堵转 1.8 A、空载 70 mA）
%            + 实测轮径 76 mm；PWM 20 kHz / 4199 计数（TIM2 PSC=0, ARR=4199, 84 MHz）
%   模型：V_eff = D*V_bat；i = (V_eff - Ke*w)/R；tau = Kt*i
%         => tau(D,w) = D*tau_stall - (tau_stall/w_nl)*w      （一族平行线）
%            w_nl(D)  = D*w_nl0
V   = 12.0;
Rpm = 170;                       % 输出轴空载转速
w_nl0 = Rpm/60*2*pi;             % rad/s
tau_s = 3.3*0.0980665;           % N·m，最大(堵转)扭矩
I_s   = 1.8;  I_nl = 0.070;
R     = V/I_s;                   % 6.67 ohm（忽略电刷压降）
Ke    = (V - I_nl*R)/w_nl0;      % V·s/rad
Kt    = tau_s/I_s;               % N·m/A
fprintf('=== 手册数据反推 ===\n');
fprintf('  w_nl0 = %.2f rad/s (%.0f rpm)   tau_stall = %.4f N·m (%.2f kg·cm)\n', w_nl0, Rpm, tau_s, tau_s/0.0980665);
fprintf('  R = %.2f ohm   Ke = %.3f V·s/rad   Kt = %.3f N·m/A\n', R, Ke, Kt);
fprintf('  理想电机应满足 Kt == Ke（SI）。此处 Kt/Ke = %.2f  -> 手册自相矛盾\n', Kt/Ke);
fprintf('  但斜率 tau_stall/w_nl0 = %.4f N·m/(rad/s)，等效 Kt*Ke/R = %.4f  -> 斜率是自洽的\n\n', ...
        tau_s/w_nl0, Kt*Ke/R);

Rw = 0.038;  v_nl = w_nl0*Rw;
fprintf('=== 轮端（等效） ===\n');
fprintf('  v_nl = %.3f m/s   stall 力(单轮) = %.2f N\n', v_nl, tau_s/Rw);
fprintf('  PWM: 84 MHz / 4200 = %.1f kHz, 1 count = %.3f%% 占空比\n\n', 84e6/4200/1e3, 100/4199);

% (1) 转矩-转速族
w = linspace(0, w_nl0*1.05, 200);
Ds = [0.2 0.4 0.6 0.8 1.0];
f = figure('Visible','off','Position',[60 60 1100 760],'Color','w');
subplot(2,2,[1 2]); hold on; grid on; box on;
for k = 1:numel(Ds)
    tau = Ds(k)*tau_s - (tau_s/w_nl0)*w;
    tau(tau < 0) = NaN;
    plot(w*Rw, tau, 'LineWidth', 1.6, 'DisplayName', sprintf('D = %.0f%%', Ds(k)*100));
end
% 工作点：0.4 m/s，满占空比
plot(0.4, tau_s - (tau_s/w_nl0)*(0.4/Rw), 'ko', 'MarkerSize', 8, 'MarkerFaceColor','k', ...
     'DisplayName','0.4 m/s @ 100%');
xlabel('轮速 v [m/s]'); ylabel('单轮转矩 \tau [N·m]');
title('平均电压模型：\tau = D·\tau_{stall} − (\tau_{stall}/v_{nl})·v   （一族平行线）');
legend('Location','northeast'); xlim([0 w_nl0*Rw*1.02]);

% (2) 无载转速 vs 占空比
subplot(2,2,3); hold on; grid on; box on;
Dv = linspace(0,1,200);
plot(Dv*100, Dv*v_nl, 'b-', 'LineWidth', 1.8, 'DisplayName','无载 v_{nl}(D) = D·v_{nl0}');
yl = [0 1.1*v_nl];
patch([0 4.05 4.05 0],[0 0 yl(2) yl(2)],[0.95 0.9 0.85],'EdgeColor','none','FaceAlpha',0.8, ...
      'DisplayName','静摩擦死区 4.05% (MOTOR_DEADBAND 170)');
xlabel('占空比 D [%]'); ylabel('无载轮速 [m/s]');
title('无载转速 vs 占空比（含实测死区）'); legend('Location','southeast'); xlim([0 100]); ylim(yl);

% (3) 恒定负载下
subplot(2,2,4); hold on; grid on; box on;
for tl = [0 0.05 0.10 0.15]
    % tau = D*tau_s - (tau_s/v_nl)*v  -> v = (D*tau_s - tl)*v_nl/tau_s
    vv = (Dv*tau_s - tl)*v_nl/tau_s;
    vv(vv < 0) = NaN;
    plot(Dv*100, vv, 'LineWidth', 1.5, 'DisplayName', sprintf('负载 %.2f N·m', tl));
end
xlabel('占空比 D [%]'); ylabel('轮速 [m/s]');
title('带恒定负载转矩时的 D→v'); legend('Location','southeast'); xlim([0 100]);

exportgraphics(f, fullfile(fileparts(mfilename('fullpath')),'docs','pwm_torque_speed.png'), 'Resolution', 140);
close(f);
fprintf('written: matlab/docs/pwm_torque_speed.png\n');

% (4) 关键数值
fprintf('=== 关键数值（12 V） ===\n');
fprintf('  D=100%%, v=0    : tau = %.3f N·m/轮 (%.2f kg·cm), 合计推力 %.1f N\n', tau_s, tau_s/0.0980665, 2*tau_s/Rw);
for vv = [0 0.2 0.4 0.6]
    Dneed = vv/v_nl;
    tauAvail = tau_s - (tau_s/v_nl)*vv;
    fprintf('  v=%.1f m/s : 无载需 D=%.1f%%；满占空比可用转矩 %.3f N·m/轮 -> 加速度能力 %.1f m/s^2\n', ...
            vv, Dneed*100, max(tauAvail,0), max(2*tauAvail/Rw/0.77,0));
end
fprintf('\n  电时间常数：L≈0.3~1 mH, R=%.2f -> tau_e = %.0f~%.0f us (拐点 %.1f~%.1f kHz)\n', ...
        R, 0.0003/R*1e6, 0.001/R*1e6, R/0.001/2/pi/1e3, R/0.0003/2/pi/1e3);
fprintf('  PWM 20 kHz >> 拐点 -> 平均电压模型成立（电流纹波小）\n');
end
