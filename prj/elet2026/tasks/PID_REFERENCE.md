# 公开平衡车工程的 PID 对照分析

> 目的：用两个 star 最高的开源双轮自平衡工程，对照我们的三环 PID，找出可借鉴/可改进的点。
> 第三方代码放在仓库外（`others/`，已加入 `.gitignore`），**只借鉴思路，不复制代码**。

## 1. 参考工程

| 工程 | star | 语言 | 许可证 | 控制代码位置 |
|---|---|---|---|---|
| [`mahowik/BalancingWii`](https://github.com/mahowik/BalancingWii) | 305 | C++ (Arduino/AVR) | 无 LICENSE（派生自 MultiWii，通常 GPL） | `BalancingWii.cpp:1236-1300`、`IMU.cpp` |
| [`LuckyYoon/autonomous-self-balancing-vehicle`](https://github.com/LuckyYoon/autonomous-self-balancing-vehicle) | 277 | C (STM32F411 + ODrive 力矩模式) | **Apache-2.0** | `docs/STM32/Core/Src/main.c:455-511` |
| （对照）[`JJulio/b-robot`](https://github.com/JJulio/b-robot) | 157 | Arduino + 步进电机 | **GPL-2.0** | `B_ROBOT/B_ROBOT.ino:212-252, 824-872` |

> 许可证提醒：b-robot 是 GPLv2、BalancingWii 派生自 GPL 的 MultiWii。**不能把它们的源码并进本仓库**，
> 否则会把整个项目拖成 GPL。本文只描述算法，我们按自己的风格重写。

## 2. BalancingWii（305★）：位置→速度 PI→角度 PD，输出积分成速度指令

```cpp
// BalancingWii.cpp
1236: actualSpeed = (actualMotorSpeed[1] - actualMotorSpeed[0])/2;      // 左右平均
1241: if (f.POSHOLD_MODE && abs(targetSpeed)<15 && abs(steering)<15)
1242:     positionError += actualSpeed * cycleTime * 1e-6f;               // 位置 = 速度积分
1244: else positionError = 0.0f;                                         // ← 行驶时清零
1250: actualAveragedSpeed = 0.92*actualAveragedSpeed + 0.08*actualSpeed; // ← 速度低通
1251: error = targetSpeed - actualAveragedSpeed - positionError*PIDPOS.P8*0.01f;
1253: speedErrorI = constrain(speedErrorI + (error*cycleTime)>>11, -20000, 20000);
1257: targetAngle = (error*PIDSPEED.P8)>>7
1259:             + constrain((speedErrorI*PIDSPEED.I8)>>14, -maxTargetAngle/6, maxTargetAngle/6);
1261: targetAngle = constrain(targetAngle, -maxTargetAngle, maxTargetAngle);  // 13°
1265: currAngle = att.angle[CURRENT_AXIS] + conf.angleTrim[CURRENT_AXIS];    // ← 配平
1269: angleError = targetAngle - currAngle;
1272: acceleration = (angleError*PIDANGLE.P8)>>4 - (imu.gyroData*PIDANGLE.D8)>>5;
1276: speed = constrain(speed + acceleration*(cycleTime*1e-6f), -MAX_SPEED, MAX_SPEED);
```

要点：

1. **位置只是"速度的积分"，且仅在静止时累计**（行驶时清零）→ 避免行驶时位置 windup；
2. **速度先低通**再进速度环（0.92/0.08 ≈ 一阶 10~15 Hz）；
3. **速度环 I 的贡献单独限到 ±maxTargetAngle/6**（不是限积分状态）——与我们 speed/yaw 环一致 ✅；
4. `angleTrim` 加在**测量角**上、**所有模式生效** → 就是我们的 `PID_ATT_LEAN_REF_DEG`；
5. **rise mode**：`|angle|` 在 25°~80° 时用动态增益 `dynK` 帮忙从倒地状态爬起（1279-1300+）；
6. 陀螺本身做了平滑（`IMU.cpp:35` 的 3/4+1/4，`IMU.cpp:67` 的可配 `Smoothing`）。

## 3. LuckyYoon（277★）：单环 PID（角度）+ 外环"自动配平"

```c
// main.c
458: gy_filtered = GYRO_LPF_ALPHA*gy_rad + (1-GYRO_LPF_ALPHA)*gy_filtered;  // 陀螺低通
461: angle = CF_ALPHA*(angle + gy_rad*DT) - (1-CF_ALPHA)*accel_angle;       // 互补滤波
463: if (fabsf(angle) > FALL_LIMIT) { ODESC_Send("c 0 0"); integral=0; gy_filtered=0;
468:                                 torque_sum=0; outer_tick=0; continue; }  // ← 倾倒保护
473: error = setpoint - angle;
474: integral = clamp(integral + error*DT, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
475: output = Kp*error + Ki*integral - Kd*gy_filtered;                       // Kp650 Ki0 Kd80
476: output = clamp(output, -MAX_TORQUE, MAX_TORQUE);
489: torque_sum += output; outer_tick++;
491: if (outer_tick >= OUTER_INTERVAL_TICKS) {                               // ← 自动配平
497:     if (fabsf(avg_torque) > TORQUE_DEADBAND) {
499:         correction = K_outer*avg_torque;
500:         correction = clamp(correction, -SETPOINT_SLEW_RATE, SETPOINT_SLEW_RATE);
501:         setpoint += correction;  setpoint = clamp(setpoint,-SETPOINT_LIMIT,SETPOINT_LIMIT);
```

要点：

1. **倾倒保护**：`|angle| > FALL_LIMIT` 立刻输出 0 并清积分/滤波/外环状态；
2. **自动配平**：把"平均输出力矩"慢速积分进角度设定值（带死区、斜坡、限幅）——等于**自动学 lean_ref**；
3. **setpoint 斜坡限制**（每拍只走 `SETPOINT_SLEW_RATE`）；
4. 陀螺低通后再进 D；互补滤波自算（与培训框图 §2 公式一致）；有母线电压监测。

## 4. b-robot（157★）：速度 P(I) → 角度 PD，步进电机（速度指令）

```c
// B_ROBOT.ino
222: output = Kp*error + (Kd*(setPoint - setPointOld) - Kd*(input - PID_errorOld2))/DT;
247: PID_errorSum += constrain(error, -ITERM_MAX_ERROR, ITERM_MAX_ERROR);   // 单步误差限幅
248: PID_errorSum  = constrain(PID_errorSum, -ITERM_MAX, ITERM_MAX);        // 积分状态限幅
824: Kp = KP_RAISEUP; Kd = KD_RAISEUP; Kp_thr = 0; Ki_thr = 0;             // ← riseup 第二套增益
```

要点：D 项拆分（测量微分 + 少量设定值微分）、积分"单步误差限幅 + 状态限幅"、
**两套增益（正常/起身）**、速度由步进脉冲周期测量（M/T 法）。

## 5. 与我们实现的对比

| 技术点 | BalancingWii | LuckyYoon | b-robot | **我们** |
|---|---|---|---|---|
| 环结构 | 位置→速度PI→角度PD | 单环 PID + 外环配平 | 速度P(I)→角度PD | **位置PD→速度PID→角度PD** |
| 积分限幅 | 限贡献(1/6 倾角) | 限状态 | 单步误差+状态 | **限贡献 + 条件积分** ✅ |
| 位置积分门控 | ✅ 仅静止时累计 | — | — | ❌ 位置是纯 P（无积分） |
| 速度低通 | ✅ 0.92/0.08 | — | — | ❌ 无 |
| D 项信号 | 平滑后陀螺 | 低通陀螺 | 测量微分 | ⚠️ 原始陀螺 |
| 配平 lean_ref | ✅ angleTrim（全模式） | ✅ 自动学习 | — | ✅ 手动（TUNE 17，全模式） |
| 倾倒保护 | 起身模式 | ✅ 断输出+清状态 | raiseup 增益 | ❌ **无** |
| setpoint 斜坡 | — | ✅ | — | ❌ 无 |
| 低速测速 | 计数 | — | ✅ 周期法 | ✅ **已实现 M/T（2026-11-30）** |

**我们的领先项**（重构时别丢）：三级串级完整（含位置环）、速度前馈抵消反电动势、
10 ms 延迟预测、摩擦前馈（tanh 平滑）、yaw 角度/速率双环、参数唯一事实源、
自动调参 + 仿真验证 + 遥测/无线调参。

## 6. 值得改进（按收益排序）

### P0-1 倾倒保护（LuckyYoon main.c:463-471）

现状：3 N 推力必倒，倒下后内环仍持续输出 → 堵转发热、可能撞线/撞墙。
做法：`|pitch| > 40°` 持续 50 ms → PWM=0、STBY 低、清所有积分/滤波状态、蜂鸣；
退出条件为收到 STOP/HOLD 命令或人工复位。**零调参风险，纯安全项。**

### P0-2 速度低通：**评估后放弃**；陀螺仪**不滤波**（BalancingWii:1250）

- **速度**：曾按 20 Hz（α = 0.92）实现并实测，随后**删除**。扫频结论（`matlab/lpf_study.m`，`SIMULATION.md` §8.8）：
  | fc | 速度阶跃超调 | 低速(50 mm/s)纹波 |
  |---|---|---|
  | 不滤波 | 5.5 % | 15.5 mm/s |
  | 20 Hz | 5.3 % | 7.75 mm/s |
  | 12 Hz | 10.6 % | — |
  | 8 Hz | **21.7 %** | — |
  | ≤6 Hz | 位置环发散 | — |

  测量误差 RMS 最好也只从 2.37 降到 2.15 mm/s（−9%）——**收益不值复杂度与滞后**。
  要真正改善低速测速只能做 **M/T 周期法**，但它需要编码器边沿的时间戳：
  一个引脚只能选一个功能（`TIM3_CH1` 与 `GPIO_EXTI` 不能共存），所以要么加一根线到空闲定时器的
  输入捕获引脚、要么把编码器改成软件解码（会动到最可靠的位置链路）——两条都不做。
  低速精度由**位置环（0.155 mm/计数）+ 光电见线**兜住。
- **陀螺仪：明确不加低通**。D 项上任何 LPF 都直接吃相位裕度（我们 PM 只有 47.5°），
  且 ATK-MS901M 模块内部已做融合/滤波；实车若见高频抖，先查机械减震/接线/供电，而不是加滤波。

### P0-3 目标倾角斜坡限制（LuckyYoon:500）

现状：中环输出直接作为内环目标，换段时是阶跃。
做法：`target_pitch` 变化率限 40~60 °/s；仿真可直接验证冲击/超调变化。

### P1-1 自动配平（LuckyYoon:489-503 思路）

现状：`PID_ATT_LEAN_REF_DEG` 靠人工标定。
做法：静止判据（|v| 小、|target_speed|≈0、位置误差小）下，把共模 PWM 的慢平均
乘一个小增益积分进 lean_ref（带死区/斜坡/限幅），实车自动收敛到平衡角。

### P1-2 换段时清速度环 I（BalancingWii 的门控思路）

现状：`SpeedController_Reset()` 只在**状态**切换时调用；POSITION→POSITION 换段时
速度环 I 会带着上一段的"巡航倾角"，新段起步/停车瞬态会偏。
做法：新 POSITION 命令且目标距离方向与当前速度方向相反时清 I。

### P2-1 起身模式（两个项目都有）

倒地后自动爬起：`|pitch|` 在 25°~80° 时切到第二套增益（Kp 更小、Kd 更大）+ 关速度环。
价值取决于"一键站立"是否允许从倒地开始。

### P2-2 低速 M/T 测速（b-robot）

**已解决（2026-11-30）**：改为 1 kHz 采样 + **M/T 测速**——高速用 20 ms 滑动窗（保持 7.75 mm/s 分辨率），低速用计数触发（N=16，靠 DWT 实测时间）。50 mm/s 时相对误差由 ±15% 降到 **≈±1%**，10 mm/s 时由 ±77% 降到 **≈±0.2%**。详见 `ARCH_1KHZ.md` 与 `encoder.c`。
可与差分法按速度切换（交叉点 ~150 mm/s）。

## 7. 复现

```powershell
# 参考工程（仅本地，不入库；others/ 已被 .gitignore 排除）
git clone --depth 1 https://github.com/mahowik/BalancingWii.git others/BalancingWii
git clone --depth 1 https://github.com/LuckyYoon/autonomous-self-balancing-vehicle.git others/autonomous-self-balancing-vehicle
git clone --depth 1 https://github.com/JJulio/b-robot.git others/b-robot
```
