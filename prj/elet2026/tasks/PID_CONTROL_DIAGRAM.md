# PID 层级控制图（当前代码实现）

> 文件：`tasks/PID_CONTROL_DIAGRAM.md`  
> 对应实现：`tasks/pid_task.c` / `tasks/pid_task.h`  
> 所有频率、PID 增益和限幅值集中定义在 `tasks/robot_config.h`。  
> 说明：图中限幅值来自当前宏定义；PID 参数目前仍为 `0.0f`，结构正确但尚未实车整定。

> **2026-11-30 架构变更**：下面的 Mermaid 图与标注反映**变更前**的 250/50/10 Hz 结构。
> 当前实现请以 [`ARCH_1KHZ.md`](ARCH_1KHZ.md) 为准。新旧对应：
>
> | 项 | 变更前 | 变更后 |
> | --- | --- | --- |
> | 内环节拍源 | MS901M 250 Hz | **MPU6050 DRDY 1 kHz**（`FASTIMUDONE`） |
> | 内环 | 250 Hz | **1 kHz** |
> | 中环 | 50 Hz（`tick % 5`） | **250 Hz**（每个 MS 帧） |
> | 外环 | 10 Hz（`tick % 25`） | **25 Hz**（每 10 次中环） |
> | 控制队列 | 50 Hz | 50 Hz（每 5 次中环） |
> | 测速 | 20 ms 固定窗 @50 Hz | **M/T**：高速 20 ms 滑动窗 / 低速计数触发 N=16 |
> | 姿态 | MS 角度 + 固定 11 ms 外推 | **predict-reset**（MS 锚点 + MPU 1 kHz 积分） |
> | 快照/遥测 | 80 B / 86 B | **84 B / 90 B** |
> | 调度 | `PIDTask_NextLoopTick()` 分频 | **`PIDTask_UpdateSchedule()` 事件驱动** |
>
> `controlTask` 负责生成 POSITION/SPEED 目标（调参、原地停止、路径测试、巡线/对齐、四次 zigzag）；
> 本文只描述 PID 内部三环，状态机与巡线公式见 [`CONTROL_TASK.md`](CONTROL_TASK.md)。

## 1. 总体任务与数据流

```mermaid
flowchart TD
    IMU["ATK-MS901M 九轴<br/>USART3 RX DMA<br/>250 Hz / 4 ms"] -->|"DMA 完成中断"| SEM["IMUdatadoneBinarySem"]
    SEM --> PID["StartPIDTask<br/>优先级 28<br/>每帧执行一轮"]
    PID --> PARSE["IMU_Parse()<br/>IMU_GetData()<br/>250 Hz"]
    PARSE --> CQ["PIDTask_UpdateControlQueue()<br/>50 Hz 分频轮询"]
    CQ --> STATE{"s_pid_state"}
    STATE -->|"00 STOP"| STOP["PIDTask_StateStop()<br/>PWM = 0"]
    STATE -->|"01 POSITION"| POS["PIDTask_StatePosition()<br/>10 / 50 / 250 Hz"]
    STATE -->|"10 SPEED"| SPD["PIDTask_StateSpeed()<br/>50 / 250 Hz"]
    STATE -->|"11 ATTITUDE"| ATT["PIDTask_StateAttitude()<br/>250 Hz"]
    POS --> OUT["SETPWM()<br/>左/右 PWM + 方向"]
    SPD --> OUT
    ATT --> OUT
    STOP --> OUT
    PID --> LCD["PIDTask_UpdateDisplayQueue()<br/>50 Hz<br/>调试快照"]
    OUT --> MOTOR["TIM2 CH3/CH2<br/>20 kHz<br/>LF/LB/RF/RB<br/>STBY=PC1"]
```

### 任务与频率

| 对象 | 频率 / 周期 | 触发方式 | 说明 |
|---|---:|---|---|
| MPU6050 快路 | **1 kHz / 1 ms** | `EXTI15_10`（PA15 DRDY）→ I2C1 DMA → `FASTIMUDONE` | 6 B/帧，pitch 角速度 |
| ATK-MS901M 角度锚点 | 250 Hz / 4 ms | USART3 RX DMA 完成 | 28 B/周期，姿态 + 陀螺/加速度 |
| `StartPIDTask` | **1 kHz** | `FASTIMUDONE`（3 ms 存活超时） | 不调用 `osDelayUntil()`，跟随 MPU DRDY |
| `controlTask` | 50 Hz / 20 ms | `osDelayUntil()` | 赛题流程、路径状态机、Controlqueue 生产者 |
| `Controlqueue` 轮询 | 50 Hz / 20 ms | 每 5 次中环（`s_run_ctrl`） | 读模式与目标 |
| 位置外环 | **25 Hz / 40 ms** | 每 10 次中环（`s_run_outer`） | 位置 PD -> 目标速度 |
| 中环 | **250 Hz / 4 ms** | 每个 MS 帧（`s_run_middle`） | 速度 PD、yaw 角度 PD |
| 内环 | **1 kHz / 1 ms** | 每个 `FASTIMUDONE` | Pitch PD（外推角）+ yaw rate PI -> PWM |
| 编码器采样 | **1 kHz / 1 ms** | PID 内环 | 位置缓存 + M/T 测速（高速滑动窗 / 低速计数触发） |
| 调试快照 | 50 Hz / 20 ms | 每 20 次内环 | **84 B** `LCD_Data_t`（含 MPU 角速度/状态）；USART6 50 Hz 发 **90 B**，OLED 按 DMA 就绪刷新 |
| OLED 显示 | 约 20~25 Hz | 独立 `displayTask` | 只读调试快照和运行计数，不参与控制 |

> `defaultTask` 优先级 44 只做初始化；PID 为 28，`controlTask` 为 13，`displayTask` 为 8。  
> PID 的 250 Hz 节拍完全由 IMU DMA 信号量驱动；没有 IMU 帧时 PID 不运行。

> 每层 `dt` 优先使用 DWT CYCCNT 实测值；DWT 不可用或间隔异常时回退到标称
> `4 ms / 20 ms / 100 ms`，并按 `20 ms / 100 ms / 500 ms` 上限截断，防止 D/I 项被异常放大。

## 2. 位置模式（POSITION）详细层级

```mermaid
flowchart LR
    CMD["Controlqueue<br/>50 Hz<br/>value1 = 目标位移，mm<br/>value2 = 目标 yaw，0.1°"] --> DREF["目标距离 d_ref（m）"]
    ENC["编码器 TIM3/TIM4<br/>中环 50 Hz 读取<br/>计数 × 米/计数"] --> DFB["当前距离<br/>d_meas = position_m - position_start_m"]
    DREF --> ED["位置误差<br/>e_d = d_ref - d_meas"]
    DFB --> ED

    subgraph OUTER["位置外环 10 Hz / 100 ms"]
        ED --> PDD["位置 PD<br/>v_ref = Kp_d*e_d + Kd_d*Δe_d/dt"]
        PDD --> CLD["限幅 ±0.5 m/s"]
    end

    CLD --> VREF["目标速度 v_ref（m/s）"]
    ENC --> VFB["当前共模速度<br/>v_meas，m/s"]
    VREF --> EV["速度误差<br/>e_v = v_ref - v_meas"]
    VFB --> EV

    subgraph MIDDLE["中环 50 Hz / 20 ms"]
        EV --> PDV["速度 PD<br/>θ_ref = Kp_v*e_v + Kd_v*Δe_v/dt"]
        PDV --> CLV["限幅 ±10°"]
        YREF["目标 yaw 角<br/>相对首次进入零点"] --> EY["yaw 误差<br/>e_yaw = wrap180(yaw_ref - yaw_meas)"]
        YFB["IMU 九轴 yaw<br/>相对角"] --> EY
        EY --> PDY["yaw 角度 PD<br/>ω_ref = Kp_a*e_yaw + Kd_a*Δe_yaw/dt"]
        PDY --> CLY["限幅 ±180°/s"]
    end

    subgraph INNER["内环 250 Hz / 4 ms"]
        CLV --> THREF["目标 pitch θ_ref"]
        THREF --> EP["pitch 误差<br/>e_pitch = pitch_meas - θ_ref"]
        PITCH["IMU pitch / pitch_rate"] --> EP
        EP --> PDP["Pitch PD<br/>common = Kp_p*e_pitch + Kd_p*pitch_rate"]
        PDP --> CLP["限幅 ±4199（共模满量程）"]

        CLY --> EW["yaw rate 误差<br/>e_ω = ω_ref - yaw_rate_meas"]
        YRATE["IMU yaw_rate"] --> EW
        EW --> PIY["Yaw rate PI<br/>diff = Kp_ω*e_ω + Ki_ω*∫e_ω<br/>积分按 PWM 贡献限幅 + 条件积分"]
        PIY --> CLW["限幅 ±2100（差模留一半给共模）"]

        CLP --> MIX["PWM 合成<br/>left = common - diff<br/>right = common + diff"]
        CLW --> MIX
        MIX --> PWMOUT["SETPWM<br/>左右 PWM + 方向<br/>TIM2 20 kHz"]
    end
```

### 位置模式要点

- 编码器只使用**共模量**：左右平均位置/速度；没有编码器差模转向。
- 每次收到 POSITION 命令都会重新锁存 `position_start_m`（以当前共模位置为新的 0 点，单位 m）；
- 收到 POSITION 命令的当拍会**强制位置外环立即执行一次**，即使当前 tick 不是
  10 Hz 时隙；中环仍按 50 Hz 调度，内环每个 4 ms tick 执行；
- POSITION 是锁存状态：队列为空不会自动退出，外环继续按 10 Hz 运行，直到新的
  STOP/SPEED/ATTITUDE/POSITION 命令；
- yaw 零点只在**第一次从非位置模式进入位置模式**时锁存；同一位置模式内新命令直接覆盖目标 yaw 角，不累加。
- 外环 10 Hz 的输出是速度目标；中环 50 Hz 再把它变成目标倾角；内环 250 Hz 负责真正稳定车体。
- 中环在每个 tick 先读编码器，再计算速度和 yaw 角度环；内环每个 4 ms tick 都执行。
- `tick == 0` 时执行顺序是：**位置外环 -> 中环 -> 内环**（外环使用上一中环更新后的共模位置）。

## 3. 速度模式（SPEED）

```mermaid
flowchart LR
    CMD["Controlqueue SPEED<br/>value1 = 目标速度，mm/s<br/>value2 = 目标 yaw rate，1°/s"] --> EV["速度误差<br/>e_v = v_ref - v_meas"]
    ENC["编码器 50 Hz<br/>共模速度 v_meas"] --> EV

    subgraph MID["中环 50 Hz / 20 ms"]
        EV --> PD["速度 PD<br/>θ_ref = Kp_v*e_v + Kd_v*Δe_v/dt"]
        PD --> CLP["限幅 ±10°"]
        CMD --> CLY["目标 yaw rate 限幅 ±180°/s"]
    end

    subgraph INNER["内环 250 Hz / 4 ms"]
        CLP --> PITCH["Pitch PD -> common"]
        IMUP["IMU pitch / pitch_rate"] --> PITCH
        CLY --> YAW["Yaw rate PI -> diff"]
        IMUY["IMU yaw_rate"] --> YAW
        PITCH --> MIX["left = common - diff<br/>right = common + diff"]
        YAW --> MIX
        MIX --> OUT["SETPWM<br/>TIM2 20 kHz"]
    end
```

速度模式特点：

- 没有位置外环；
- 有速度中环，但**没有 yaw 角度环**；
- `value2` 直接作为目标 yaw rate，再限幅到 ±180°/s；
- 不使用 yaw 零点；
- 编码器只提供共模速度。

## 4. 姿态模式（ATTITUDE）

```mermaid
flowchart LR
    CMD["Controlqueue ATTITUDE<br/>value1 = 目标 pitch，0.1°<br/>value2 = 目标 yaw rate，1°/s"] --> CLP["目标 pitch 限幅 ±30°"]
    CMD --> CLY["目标 yaw rate 限幅 ±180°/s"]

    subgraph INNER["内环 250 Hz / 4 ms"]
        CLP --> EP["e_pitch = pitch_meas - pitch_ref"]
        IMUP["IMU pitch / pitch_rate"] --> EP
        EP --> PDP["Pitch PD -> common"]
        CLY --> EW["e_ω = ω_ref - yaw_rate_meas"]
        IMUY["IMU yaw_rate"] --> EW
        EW --> PIY["Yaw rate PI -> diff"]
        PDP --> MIX["left = common - diff<br/>right = common + diff"]
        PIY --> MIX
        MIX --> OUT["SETPWM<br/>TIM2 20 kHz"]
    end
```

姿态模式特点：

- 只跑 250 Hz 内环，便于单独整定 Pitch PD / yaw rate PI；
- 没有位置外环和速度中环；
- 目标 pitch、目标 yaw rate 直接来自 `Controlqueue`；
- 不使用 yaw 角度环，不使用编码器位置/速度。

## 5. 停止模式（STOP）

```mermaid
flowchart LR
    CMD["Controlqueue STOP<br/>mode = 00"] --> STOP["PIDTask_StateStop()"]
    STOP --> PWM["PIDTask_WriteOutput(0, 0)"]
    PWM --> OUT["SETPWM 左右 compare=0<br/>短路刹车"]
```

停止时仍按 50 Hz 轮询 `Controlqueue`，等待下一条命令。

## 6. 控制方程与符号约定

### 6.1 位置外环（10 Hz）

```text
e_d(k) = d_ref - d_meas(k)
d_meas = position_m - position_start_m
v_ref = Kp_d * e_d(k) + Kd_d * (e_d(k) - e_d(k-1)) / dt
v_ref = clamp(v_ref, ±0.5 m/s)
```

- `d_ref`、`d_meas` 单位：m；
- `position_start_m` 在收到 POSITION 命令时锁存，单位 m；
- 输出 `v_ref` 是速度中环的目标，单位 m/s。

### 6.2 速度中环（50 Hz）

```text
e_v(k) = v_ref - v_meas(k)
θ_ref = Kp_v * e_v(k) + Kd_v * (e_v(k) - e_v(k-1)) / dt
θ_ref = clamp(θ_ref, ±10°)
```

- `v_meas` 是编码器共模速度，单位 m/s；
- 输出 `θ_ref` 是内环的目标 Pitch。

### 6.3 yaw 角度环（50 Hz，仅位置模式）

```text
e_yaw(k) = wrap180(yaw_ref - yaw_meas_relative)
ω_ref = Kp_a * e_yaw(k) + Kd_a * (e_yaw(k) - e_yaw(k-1)) / dt
ω_ref = clamp(ω_ref, ±180°/s)
```

- `yaw_meas_relative = wrap180(yaw_meas_absolute - yaw_zero)`；
- 位置模式第一次进入时锁存 `yaw_zero`；
- 输出 `ω_ref` 是 yaw rate 内环的目标。

### 6.4 Pitch 内环（250 Hz）

```text
e_pitch = pitch_meas - θ_ref
common = Kp_p * e_pitch + Kd_p * pitch_rate
common = clamp(common, ±4199)
```

注意当前代码的 Pitch 误差符号是：

```text
e_pitch = current_pitch - target_pitch
```

而不是 `target - current`。改符号前必须同步确认 IMU pitch 方向和电机正方向。

### 6.5 yaw rate 内环（250 Hz）

```text
e_ω = ω_ref - yaw_rate_meas

I_limit = min(PID_YAW_INTEGRAL_AUTHORITY * PID_ATT_MAX_DIFF_PWM,
              PID_YAW_MAX_INTEGRAL) / Ki_ω          // 单位 deg

I(k) = I(k-1) + e_ω * dt        // 仅当 diff 未同向饱和时才累加
I(k) = clamp(I(k), ±I_limit)

diff = Kp_ω * e_ω + Ki_ω * I(k)
diff = clamp(diff, ±PID_ATT_MAX_DIFF_PWM)           // 默认 ±2100
```

- `I` 的单位是 deg（角速度误差对时间的积分），`Ki_ω` 的单位是 PWM/deg；
- 真正需要限幅的是积分项贡献 `Ki_ω * I`（PWM）：默认最多占差模上限的 30%
  （`PID_YAW_INTEGRAL_AUTHORITY = 0.3`），再与 `PID_YAW_MAX_INTEGRAL`（PWM）取小；
- 差模已经饱和、且误差仍要求同向增大时冻结积分（条件积分），
  避免堵转 / 低电压 / 大摩擦时积分顶满，松手后原地猛转；
- 旧实现把 `I` 直接限到 4199 deg，等于没有限幅（`Ki_ω` 稍大时几十度的积分就已经顶满输出）。

### 6.6 PWM 合成与执行器

```text
pwm_left  = clamp(common - diff, ±4199)
pwm_right = clamp(common + diff, ±4199)
```

- 正 PWM = 正转，负 PWM = 反转；
- `SETPWM()` 把有符号 PWM 转成方向引脚 + TIM2 比较值；
- TIM2：20 kHz，ARR = 4199；
- `compare = 0` 时左右方向引脚都为 0，短路刹车。

## 7. Controlqueue 命令协议

`Controlqueue` 是 CubeMX 创建的 **6 字节 / 48 位消息队列**，深度 1；PID 按 **50 Hz** 轮询。

```text
bit 47..46 : mode
bit 31..16 : value1（int16）
bit 15..0  : value2（int16）
```

| mode（二进制） | 模式 | value1 | value2 |
|---|---|---|---|
| `00` | STOP | 忽略 | 忽略 |
| `01` | POSITION | 目标共模位移，mm | 目标 yaw 角，0.1°（相对首次进入零点） |
| `10` | SPEED | 目标共模速度，mm/s | 目标 yaw rate，1°/s |
| `11` | ATTITUDE | 目标 Pitch，0.1° | 目标 yaw rate，1°/s |

补充：

- 位置模式：同一模式内新的 `value2` 直接覆盖目标 yaw 角，不累加；
- 速度模式：不使用 yaw 零点，不做 yaw 角度环；
- 姿态模式：只跑内环；
- 队列深度为 1，发送失败表示上一条命令还没被 PID 取走。

## 8. 各层输入/输出汇总

| 层级 | 频率 | 输入 | 输出 |
|---|---:|---|---|
| IMU 采集/解析 | 250 Hz | USART3 DMA 原始帧 | `pitch`、`pitch_rate`、`yaw_rate`、`yaw` |
| Controlqueue | 50 Hz | 6 字节命令 | 模式 + 目标值 |
| 位置外环 | 10 Hz | 目标/当前共模距离（m） | 目标共模速度（m/s） |
| 速度中环 | 50 Hz | 目标/当前共模速度（m/s） | 目标 Pitch |
| yaw 角度环 | 50 Hz（位置模式） | 目标/当前相对 yaw | 目标 yaw rate |
| Pitch 内环 | 250 Hz | 目标/当前 Pitch、pitch_rate | 共模 PWM |
| yaw rate 内环 | 250 Hz | 目标/当前 yaw rate | 差模 PWM |
| 电机执行 | 20 kHz PWM | 左右有符号 PWM | 左右轮方向 + 占空比 |
| 调试快照 | 50 Hz | 80 字节 `LCD_Data_t` 快照 | USART6 86 B 帧（含 IMU 时间戳）；OLED 按 DMA 就绪刷新，不参与控制 |

## 9. 模式对比

| 模式 | 10 Hz 位置外环 | 50 Hz 速度中环 | 50 Hz yaw 角度环 | 250 Hz 内环 | 编码器读取 | yaw 零点 |
|---|---|---|---|---|---|---|
| STOP | — | — | — | 输出 0 | 否 | 否 |
| POSITION | 位置 PD | 速度 PD | 有 | Pitch PD + yaw rate PI | 是（共模位置/速度） | 首次进入锁存 |
| SPEED | — | 速度 PD | 无 | Pitch PD + yaw rate PI | 是（共模速度） | 不使用 |
| ATTITUDE | — | — | — | Pitch PD + yaw rate PI | 否 | 不使用 |

## 10. 当前实现注意事项

1. **PID 参数全部为 0.0f**：这张图描述的是结构和数据流，不代表当前能闭环行驶。
2. **长度单位已经统一为 m，速度单位为 m/s**：编码器在 `Encoder_Update()` 内用 `WHEEL_DIAMETER_M`、`ENCODER_COUNTS_PER_REV=1540` 转成米；Controlqueue 的 `value1` 仍用 int16，按 **mm / mm/s** 编码，进入 PID 后转成 m / m/s。
3. **轮径/轮距已实测**：`WHEEL_DIAMETER_M = 0.076`（76 mm 轮）、`WHEEL_TRACK_M = 0.170`（左右轮中心距 170 mm）；`WHEEL_TRACK_M` 当前预留给差速/里程计，共模控制暂未使用。每计数 ≈ 0.1550 mm（1540 计数/圈）。
4. **Pitch 误差符号特殊**：`e_pitch = current - target`；调试时先确认 IMU 安装方向和电机正反转。
5. **左右 PWM 合成**：`left = common - diff`，`right = common + diff`；若 yaw 转向相反，优先检查 `IMU_YAW_RATE_SIGN` 和左右电机接线。
6. **输出量程**：`PID_ATT_MAX_PWM = 4199`（TIM2 ARR 4199，满占空比）；`PID_ATT_MAX_DIFF_PWM = 2100`，差模只用约一半量程，给共模（平衡）预留头部空间，避免 `|common| + |diff| > 4199` 时一侧被单独削掉、等效共模被差模抢走。yaw rate 积分按积分项的 PWM 贡献限幅（`PID_YAW_INTEGRAL_AUTHORITY` + `PID_YAW_MAX_INTEGRAL`），并带条件积分，详见 6.5。
7. **执行顺序**：位置模式在 `tick == 0` 时先执行外环，再执行中环，最后执行内环；中环更新编码器反馈，内环每 4 ms 都执行。
8. **显示任务独立**：`displayTask` 阻塞等待 `dataToLCDQueue`，每 20 ms 收到 PID 的 50 Hz 快照；USART6 以 50 Hz 发送 86 B 遥测帧（含 IMU DMA 完成时间戳），OLED 仅在 I2C3 DMA 就绪时刷新（约 20~25 Hz），忙则跳过，不阻塞 PID 或串口。第 0 行 `P250 C50 E0` 中的 `P/C` 是用 8 个快照（约 160 ms）的 DWT 时间窗口计算的实测频率。


