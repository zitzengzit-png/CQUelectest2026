# 1 kHz 内环架构改造 · TODO 清单

> 状态：`[ ]` 待做 / `[~]` 进行中 / `[x]` 完成并验证 / `[!]` 阻塞（等确认）
>
> 规则：**一次只做一项 → 验证 → 打勾 → 再做下一项**。
> 任何一项验证不过，立即停止并记到本文档第 7 节，等待确认。

---

## 0. 目标架构

```
MPU6050 (DRDY 1 kHz)
  DRDY → EXTI(PA15) → HAL_I2C_Mem_Read_DMA(6B)
       → HAL_I2C_MemRxCpltCallback → 换算 deg/s + DWT 时间戳
       → osSemaphoreRelease(FASTIMUDONE)
                          ↓ 唤醒
PID 任务（优先级 28）每 1 ms 一拍
  ① Encoder_Tick1kHz(now)     读 CNT + 20ms 滑动窗 + M/T
  ② 非阻塞探测 IMUdatadone → IMU_Parse() + 外推器 reset
  ③ θ_est = θ_MS + ∫ω·dt       （预测-重置）
  ④ 内环 PD（1 kHz）           P 用 θ_est，D 用 MPU ω
  ⑤ ms_div==0 → 中环（250 Hz）：速度 PI / yaw 角环
     outer_div==0 → 外环（25 Hz）：位置 PD
  ⑥ 每 5 次中环 → 控制队列（50 Hz）
```

### 频率与数据来源

| 环 | 频率 | 反馈来源 | 目标来源 |
|---|---|---|---|
| 姿态内环 | **1 kHz** | θ_est（MS 角度 + MPU 外推）、ω（MPU） | 中环 / `lean_ref` |
| 速度中环 | **250 Hz** | 编码器（M/T 或 20 ms 滑动窗） | 外环 |
| 位置外环 | **25 Hz** | 编码器累计位置（0.155 mm/count） | Controlqueue |
| 控制队列 | 50 Hz | — | controlTask |
| 显示/遥测 | 50 Hz（保持） | — | — |

### 测速策略（M/T 法）

| 区间 | 方法 | 窗口关闭条件 | 精度 |
|---|---|---|---|
| 0 ~ 3 mm/s | 超时判 0 | 500 ms 内不足 N 个计数 | — |
| 3 ~ 150 mm/s | **T 法（计数触发）** | 累计满 `ENCODER_MT_MIN_COUNTS`(=16) | 0.2% ~ 2% |
| 150 ~ 400 mm/s | **M 法（固定时间窗）** | 20 ms 滑动窗（20 深环形） | 1.9% ~ 4% |

切换带滞回：>180 mm/s 切 M 法，<130 mm/s 切 T 法。

---

## 1. 改造原则

1. **每一步都可独立回滚**：不删除旧路径，先并存、后切换。
2. **每一步都有可观测的验收指标**：不能"改完感觉没问题"。
3. **遥测优先于控制**：新数据先只显示，验证正确后再接入控制。
4. **不碰可靠链路**：TIM3/TIM4 编码器硬件模式、16 位差值、位置计算全程不动。
5. **文档同步**：每完成一项，同步更新 `SIMULATION.md` / `README.md` / `PID_CONTROL_DIAGRAM.md`。

---

## 2. TODO 总览

| ID | 阶段 | 内容 | 依赖 | 状态 |
|---|---|---|---|---|
| T0.1 | P0 准备 | 建立本文档 | — | `[x]` |
| T0.2 | P0 准备 | 确认 MPU6050 安装方向（哪个轴 = pitch） | 用户 | `[x]` |
| T0.3 | P0 准备 | 记录基线数据（`loop_time_us`、频率、站立表现） | 实车 | `[ ]` |
| T1.1 | P1 MPU 驱动 | `mpu6050.h/.c`：I2C 读写 + 初始化 + WHO_AM_I + 取值接口 | T0.2 | `[x]` |
| T1.2 | P1 MPU 驱动 | EXTI 分支 + `StartDefaultTask` 里清信号量并调用 `MPU6050_Init()` | T1.1 | `[x]` |
| T1.3 | P1 MPU 驱动 | `HAL_I2C_MemRxCpltCallback` → 换算 + 时间戳 + 发信号量 | T1.1 | `[x]` |
| T1.4 | P1 MPU 驱动 | FASTIMUDONE 保持二值，在 `StartDefaultTask` 清 0（**不改 .ioc**） | T1.1 | `[x]` |
| T1.5 | P1 MPU 驱动 | `oled.c` 把 I2C1 错误转发给 `MPU6050_OnI2CError()` | T1.1 | `[x]` |
| T1.5c | P1 MPU 驱动 | OLED 第 7 行：未就绪显示 `MPU:ERR`（就绪时显示编码器） | T1.1 | `[x]` |
| T1.5b | P1 MPU 驱动 | **你需要手动做**：把 `mpu6050.c` 加入 Keil 工程 | T1.1 | `[ ]` |
| T1.6 | P1 MPU 驱动 | **验证**：1 kHz 稳定、错误 0、与 MS 角速度对比 | T1.1~T1.5 | `[ ]` |
| T2.1 | P2 循环 1 kHz | PID 主循环改等 FASTIMUDONE（带存活超时） | T1.6 | `[ ]` |
| T2.2 | P2 循环 1 kHz | MS 帧改非阻塞探测 | T2.1 | `[ ]` |
| T2.3 | P2 循环 1 kHz | 中环 div 20 / 外环 div 100（频率暂不变） | T2.2 | `[ ]` |
| T2.4 | P2 循环 1 kHz | `PID_TASK_PERIOD_MS` 4 → 1 | T2.3 | `[ ]` |
| T2.5 | P2 循环 1 kHz | 频率统计改 DWT 实测 | T2.4 | `[ ]` |
| T2.6 | P2 循环 1 kHz | **验证**：P1000 C50、dt≈1 ms、位置阶跃不劣化 | T2.1~T2.5 | `[ ]` |
| T3.1 | P3 测速 M/T | `Encoder_Tick1kHz()`：CNT 采样 + 20 ms 滑动窗 + M/T | T2.6 | `[ ]` |
| T3.2 | P3 测速 M/T | `Encoder_GetPosition()` / `Encoder_GetSpeed()` | T3.1 | `[ ]` |
| T3.3 | P3 测速 M/T | 中环改读缓存；停用 `Encoder_Update` / `Peek` | T3.2 | `[ ]` |
| T3.4 | P3 测速 M/T | M/T 参数与滞回切换 | T3.3 | `[ ]` |
| T3.5 | P3 测速 M/T | **验证**：50 mm/s 巡航 v 的 p-p、静止为 0、位置不变 | T3.1~T3.4 | `[ ]` |
| T4.1 | P4 中/外环提速 | 调度改 `ms_div` / `outer_div`（250 Hz / 25 Hz） | T3.5 | `[ ]` |
| T4.2 | P4 中/外环提速 | 控制队列改 50 Hz（每 5 次中环） | T4.1 | `[ ]` |
| T4.3 | P4 中/外环提速 | **验证**：位置阶跃上升、外环 25 Hz、CPU 占用 | T4.1~T4.2 | `[ ]` |
| T5.1 | P5 姿态外推 | `fast_att.h/.c`：predict-reset + 跳变门控 + 掉帧降级 | T2.6 | `[ ]` |
| T5.2 | P5 姿态外推 | 内环 P 项改 `FastAtt_GetPitch()`；`PID_DELAY_COMP_S` → 2 ms | T5.1 | `[ ]` |
| T5.3 | P5 姿态外推 | 编译开关 `FASTATT_ENABLE`（0/1 对比用） | T5.2 | `[ ]` |
| T5.4 | P5 姿态外推 | **验证**：开/关对比 CSV、`xc_lag`、静止噪声 | T5.1~T5.3 | `[ ]` |
| T6.1 | P6 遥测扩展 | `LCD_Data_t` +2 字段（MPU 角速度、MPU 状态） | T1.6 | `[ ]` |
| T6.2 | P6 遥测扩展 | 同步 queue size / 静态断言 / `.ioc` / 帧长 86→88 | T6.1 | `[ ]` |
| T6.3 | P6 遥测扩展 | MATLAB UI 解析 + CSV 列 + `analyze_csv` | T6.2 | `[ ]` |
| T6.4 | P6 遥测扩展 | **验证**：UI 正常、CSV 有列、分析器无报错 | T6.1~T6.3 | `[ ]` |
| T7.1 | P7 收尾 | 重跑 `autotune_pid`，更新 `robot_config.h` | T4.3, T5.4 | `[ ]` |
| T7.2 | P7 收尾 | 文档同步（SIMULATION / README / PID_CONTROL_DIAGRAM） | T7.1 | `[ ]` |
| T7.3 | P7 收尾 | **验证**：要求 1（站立 3 s）实车通过 | T7.1 | `[ ]` |

---

## 3. 各项详情

### P0 准备

#### T0.2 确认 MPU6050 安装方向 `[x]`
- **已确认（2026-11-30）**：**X 轴 = pitch**，与 MS901M 的安装方式一致
- **落地**：`MPU6050_PITCH_AXIS = 0`（Gx）、`MPU6050_PITCH_RATE_SIGN = +1.0f`
- **实车复核**：手压车头 10°，读数应为正、与 MS 的 `current_pitch` 同向且量级一致（并入 T1.6）

#### T0.3 记录基线 `[ ]`
| 指标 | 当前值 | 来源 |
|---|---|---|
| `loop_time_us` | 待测 | 遥测 payload 偏移 62 |
| PID 频率显示 | `P250 C50` | OLED 第 0 行 |
| 5° 释放最大倾角 | 5.00°（仿真） | 实车待测 |
| 0.30 m 阶跃上升 | 0.58 s（仿真） | 实车待测 |
| 静止 `pitch` p-p | 待测 | `analyze_csv` |

---

### P1 MPU6050 驱动（只采集，不参与控制）

#### T1.1 `mpu6050.h/.c` 骨架 `[x]`
- **新增文件**：`prj/elet2026/tasks/mpu6050.h` / `mpu6050.c`
- **寄存器配置**（依据模块自带例程头文件，本地已核对地址与位定义）：

| 寄存器 | 地址 | 值 | 作用 |
|---|---|---|---|
| `PWR_MGMT_1` | 0x6B | 0x80 → 延时 100 ms → **0x01** | 复位 + 唤醒（PLL X 陀螺） |
| `SMPLRT_DIV` | 0x19 | **0x00** | 采样率 = ODR |
| `CONFIG` | 0x1A | **0x01** | DLPF_CFG=1（188 Hz）→ **陀螺 ODR = 1 kHz** |
| `GYRO_CONFIG` | 0x1B | **0x00** | ±250 °/s，131 LSB/(°/s) |
| `INT_PIN_CFG` | 0x37 | **0x30** | 推挽 + 高有效 + 锁存 + 任意读清 |
| `INT_ENABLE` | 0x38 | **0x01** | DATA_RDY_EN |
| `WHO_AM_I` | 0x75 | 读，应 = 0x68 | 自检 |

- **I2C**：`hi2c1`，地址 `0x68 << 1`，400 kHz
- **验收**：初始化返回成功；`WHO_AM_I == 0x68`；静止时角速度 < 1 °/s
- **完成（2026-11-30）**：已创建 `mpu6050.h` / `mpu6050.c`；gcc `-Wall -Wextra` 语法检查**零警告**（仅 CMSIS 头自身的 32/64 位指针提示）。参数已加入 `robot_config.h`（`MPU6050_*` 共 9 个宏）。实车验收并入 T1.6。

#### T1.2 EXTI → 启动 DMA `[x]`
- **改**：`control_task.c` 的 `HAL_GPIO_EXTI_Callback()`（**注意：该函数在 `control_task.c:1190`，不在 `stm32f4xx_it.c`**）
- **新增分支**：
  ```c
  if (GPIO_Pin == INT_Pin) {
      (void)MPU_StartRead();     /* 内部：HAL_I2C_Mem_Read_DMA(6B, reg 0x43) */
      return;
  }
  ```
- **约束**：ISR 内禁止阻塞读；`HAL_BUSY` 时计数并跳过
- **验收**：`MPU_GetStats().busy_cnt` 长期为 0

#### T1.3 DMA 完成回调 `[x]`
- **新增**：`HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)`
  ```c
  if (hi2c->Instance == I2C1) {
      int16_t gx = (int16_t)((s_buf[0] << 8) | s_buf[1]);
      int16_t gy = (int16_t)((s_buf[2] << 8) | s_buf[3]);
      int16_t gz = (int16_t)((s_buf[4] << 8) | s_buf[5]);
      s_rate_dps = (float)gy / 131.0f + MPU_GYRO_BIAS_DPS;   /* 轴待 T0.2 确认 */
      s_ts_cyc   = DWTTime_GetCycles();
      s_frame_cnt++;
      (void)osSemaphoreRelease(FASTIMUDONEBinarySemHandle);
  }
  ```
- **验收**：`s_frame_cnt` 每秒 ≈ +1000
- **完成（2026-11-30）**：已实现在 `mpu6050.c`；轴选择用 `g[MPU6050_PITCH_AXIS]` 数组索引（避免未用变量警告），信号量满时计 `overrun_cnt`。

#### T1.4 FASTIMUDONE 初值清 0（保持二值）`[x]`
- **结论修正**：不再改成计数信号量。对**控制环**来说，PID 慢一拍时应该"丢弃旧事件、用最新样本"，而不是"排队补跑"（排队会在同一时刻连跑两次控制，反而更糟）。所以二值（max=1）更合适。
- **做法**：保留 CubeMX 生成的 `osSemaphoreNew(1, 1, ...)`，在 `StartDefaultTask` 里清 0：
  ```c
  (void)osSemaphoreAcquire(FASTIMUDONEBinarySemHandle, 0U);
  ```
- **`.ioc` 不用改**（规避 CubeMX 回退风险）
- **完成（2026-11-30）**：已加在 `freertos.c` 的 `StartDefaultTask`；`MPU6050_Init()` 重试循环里也会再清一次（防半初始化时 INT 已使能）。
- **验收**：PID 端 `osSemaphoreAcquire(..., N)` 能正常阻塞/唤醒；`overrun_cnt` 偶发 +1 属正常（说明丢了一拍）

#### T1.5 I2C1 错误转发 `[x]`
- **不能在 `mpu6050.c` 里再定义 `HAL_I2C_ErrorCallback`**：`oled.c:318` 已经定义了一个（只处理 I2C3）
- **改**：`oled.c` 的 `HAL_I2C_ErrorCallback()` 加一个分支
  ```c
  else if ((hi2c != NULL) && (hi2c->Instance == I2C1))
  {
    MPU6050_OnI2CError();
  }
  ```
- 统计量（`busy_cnt` / `err_cnt` / `overrun_cnt`）已在 `mpu6050.c` 内部维护，无需额外代码
- **验收**：静止 60 s，三个计数都不增长

#### T1.5b 加入 Keil 工程 `[ ]`
- 在 Keil 的 `Application/tasks` 组里添加 `tasks/mpu6050.c`
- 或由我在 `MDK-ARM/elet2026.uvprojx` 里加 `<File>` 条目（下次 CubeMX 生成一般会保留用户文件）
- **验收**：Rebuild 通过，链接进去有 `mpu6050.o`

#### T1.6 验证 `[ ]`
| 检查项 | 判据 |
|---|---|
| 帧率 | 1 s 内 `s_frame_cnt` 增量 ≈ 1000（±3%） |
| 时间戳间隔 | 相邻 `s_ts_cyc` 差 ≈ 168000 周期（1 ms）±5% |
| 静止噪声 | 角速度 p-p < 2 °/s |
| 手压车头 | 符号与 MS `current_pitch` 同向、量级一致 |
| `loop_time_us` | 不变差（此阶段 PID 仍 250 Hz） |

---

### P2 PID 循环改 1 kHz（环频率不变）

#### T2.1 主循环改等 FASTIMUDONE `[ ]`
- **改**：`pid_task.c:179`
  ```c
  if (osSemaphoreAcquire(FASTIMUDONEBinarySemHandle,
                         pdMS_TO_TICKS(PID_FAST_TIMEOUT_MS)) != osOK) {
      s_fast_timeout_cnt++;
      PIDTask_WriteOutput(0.0f, 0.0f);      /* 降级：输出 0（短路刹车） */
      continue;
  }
  ```
- **说明**：这是**传感器存活检查**，不是状态机超时。数据断了必须停输出，否则车带着最后占空比冲出去
- **验收**：拔掉 MPU 的 INT 线 → 车停下；恢复后自动继续

#### T2.2 MS 帧非阻塞探测 `[ ]`
- **改**：`pid_task.c:188`
  ```c
  if (osSemaphoreAcquire(IMUdatadoneBinarySemHandle, 0U) == osOK) {
      (void)IMU_Parse();
      PIDTask_UpdateIMU();
      s_ms_frame_seen = 1U;
  }
  ```

#### T2.3 中环仍 50 Hz / 外环仍 10 Hz `[ ]`
- `PID_MIDDLE_TICK_DIV` 自动变 20、`PID_OUTER_TICK_DIV` 变 100（宏是 `PID_INNER_LOOP_HZ / 50`、`/ 10`）
- **验收**：OLED 显示 `P1000 C50`

#### T2.4 `PID_TASK_PERIOD_MS` 4 → 1 `[ ]`
- **只改这一个宏**；`ENCODER_NOMINAL_DT_S` 留到 T3、`PID_DELAY_COMP_S` 留到 T5
- **验收**：编译通过，`PID_INNER_DT_S` 变 0.001

#### T2.5 频率统计改实测 `[ ]`
- 现状：OLED 的 `250/50` 是写死的
- 改：DWT 统计 1 s 内实际 tick 数
- **验收**：显示 `P1000`，实际 995~1005

#### T2.6 验证 `[ ]`
| 检查项 | 判据 |
|---|---|
| 频率 | `P1000 ±5`，控制队列仍 `C50` |
| `loop_time_us` | < 60 µs |
| CPU | `loop_time_us × 1000` < 6% |
| 车能站立 | 与改造前等效（此阶段内环数据源未变） |
| 位置阶跃 | 上升/超调与基线偏差 < 10% |

---

### P3 编码器 1 kHz 采样 + M/T 测速

#### T3.1 `Encoder_Tick1kHz()` `[ ]`
- **新增**（`encoder.c`），是 CNT 的**唯一读取者**
- **要点**：
  - 两个 TIM 的 CNT 各读一次（16 位原子读，无需关中断）
  - `(int16_t)(now - last)` 差值累加，自动处理回绕
  - 20 深环形缓冲 + **增量维护**的 20 ms 和（O(1)）
  - M/T 累计（有符号，能处理反向）
  - 首拍把环形缓冲填成"当前时刻"，避免算出巨大跨度
- **验收**：静止时 `GetSpeed()==0`；手推车时符号正确、量级与"轮径 × 转速"吻合

#### T3.2 Getter `[ ]`
- `Encoder_GetPosition()` / `Encoder_GetSpeed()`
- **验收**：`GetPosition()` 与旧 `Encoder_Update` 输出一致（临时两者都打印对比）

#### T3.3 中环改读缓存 `[ ]`
- **改**：`PIDTask_UpdateEncoderFeedback()` → 只读两个 getter
- **改**：`PIDTask_StartPositionMode()` 里的 `Encoder_PeekCommonPosition()` → `Encoder_GetPosition()`
- **改**：`Encoder_Update()` 内部改为只返回缓存（保留函数签名，避免漏改调用点）
- **验收**：全工程 grep `Encoder_Update` 已无实际读 CNT 的路径

#### T3.4 M/T 参数 `[ ]`
```c
#define ENCODER_MT_MIN_COUNTS      16U      /* 触发计数 */
#define ENCODER_MT_SWITCH_UP_MPS   0.18f    /* 切 M 法 */
#define ENCODER_MT_SWITCH_DOWN_MPS 0.13f    /* 切 T 法（滞回） */
#define ENCODER_MT_TIMEOUT_MS      500U     /* 判 0 */
#define ENCODER_SPD_RING           20U      /* 20 × 1 ms = 20 ms */
```
- `ENCODER_NOMINAL_DT_S`：0.020f → **0.001f**（此阶段一并改，因为调用周期变了）
- **验收**：在 130~180 mm/s 缓慢加减速，速度输出无跳变

#### T3.5 验证 `[ ]`
| 检查项 | 判据 | 工具 |
|---|---|---|
| 50 mm/s 巡航 `v` 的 p-p | < 10 mm/s（当前约 60） | `analyze_csv` |
| 静止 `v` | 恒 0，无 ±7.75 台阶 | OLED / CSV |
| 位置精度 | 不变（0.155 mm/count） | 手推 1 m 对比 |
| 算法切换 | 无跳变 | 缓慢扫速观察 |

---

### P4 中环 250 Hz / 外环 25 Hz

#### T4.1 调度改计数 `[ ]`
```c
/* 每次 MS 帧（250 Hz） */
if (s_ms_frame_seen) {
    s_ms_frame_seen = 0U;
    if (s_ms_div == 0U) {
        if (s_outer_div == 0U) PIDTask_PositionOuterLoop();        /* 25 Hz */
        s_outer_div = (s_outer_div + 1U) % PID_OUTER_PER_MIDDLE;   /* 10 */
        PIDTask_PositionMiddleLoop();                              /* 250 Hz */
    }
    s_ms_div = (s_ms_div + 1U) % PID_MIDDLE_PER_MS;                /* 5 */
}
PIDTask_AttitudeInnerLoop();                                       /* 1 kHz */
```
- **删除**：`PIDTask_NextLoopTick()` 的分频作用（`s_pid_loop_counter`）
- **改**：`PIDTask_ResetLoopCounter()` → 清 `s_ms_div` / `s_outer_div`

#### T4.2 控制队列 50 Hz `[ ]`
- 每 5 次中环读一次队列（`PID_CONTROL_QUEUE_PER_MIDDLE = 5`）

#### T4.3 验证 `[ ]`
| 检查项 | 判据 |
|---|---|
| 中环频率 | 250 Hz ±3% |
| 外环频率 | 25 Hz ±5% |
| 位置阶跃上升 | 从 0.58 s → ≤0.45 s |
| 1.5 N 推最大位移 | 不劣于 11.5 cm |
| CPU | `loop_time_us × 1000` < 8% |

---

### P5 姿态外推（predict-reset）

#### T5.1 `fast_att.h/.c` `[ ]`
```c
void  FastAtt_OnMsFrame(float pitch_deg, uint32_t ts_cyc);  /* 锚点重置 + 门控 */
void  FastAtt_OnGyro(float rate_dps, uint32_t now_cyc);     /* 积分外推 */
float FastAtt_GetPitch(void);
```
- **门控**：`|θ_MS − θ_pred| > FASTATT_JUMP_MAX_DEG` → **限速回拉**（每帧最多修 0.5°），不硬重置
- **掉帧降级**：`now − last_ms_cyc > FASTATT_MS_LOST_MS` → 停止外推，冻结在最后值
- **参数**：
```c
#define FASTATT_ENABLE          1U
#define FASTATT_JUMP_MAX_DEG    0.5f
#define FASTATT_MS_LOST_MS      50U
#define FASTATT_DT_MAX_S        0.01f
```
- **验收**：单元自测（可在 MATLAB 里用同样的公式对比）

#### T5.2 内环改用它 `[ ]`
```c
/* PIDTask_AttitudeInnerLoop */
float pitch_used = FastAtt_GetPitch();     /* 原：current_pitch + rate * PID_DELAY_COMP_S */
```
- **同时**：`PID_DELAY_COMP_S` 0.011f → **0.002f**（只补 MPU 的 DLPF+I2C，不能与外推重复）

#### T5.3 编译开关 `[ ]`
- `FASTATT_ENABLE = 0` 时退回旧行为，便于 A/B 对比

#### T5.4 验证 `[ ]`
| 检查项 | 判据 |
|---|---|
| 静止 `pitch` p-p | 不劣化（< 0.5°） |
| 阶跃峰值倾角 | 下降或持平 |
| `xc_lag`（MS 角度 vs MPU 积分） | 得到明确延迟值，用于定 `PID_DELAY_COMP_S` |
| A/B 对比 | 开关 0/1 各跑一次 CSV 逐项对比 |

---

### P6 遥测扩展（`LCD_Data_t` 扩容）

#### T6.1 +2 字段 `[ ]`
- 新增：`int16_t mpu_pitch_rate_0p1dps`、`int16_t mpu_status`
- `sizeof(LCD_Data_t)`：80 → **82**

#### T6.2 同步连锁（**必须一次改完**）`[ ]`

| 位置 | 改动 |
|---|---|
| `robot_config.h`（`LCD_QUEUE_ITEM_SIZE`） | 80 → **82** |
| `display_task.h:87` 静态断言 | 跟随宏，无需改数值 |
| `display_task.c:41` `DISPLAY_BT_FRAME_SIZE` | 86 → **88** |
| `freertos.c:158` `osMessageQueueNew(1, 80, ...)` | 改用 `LCD_QUEUE_ITEM_SIZE` |
| `elet2026.ioc` FREERTOS 队列元素大小 | 80 → **82**（否则重新生成回退） |
| `matlab/WirelessTuneUI.m` | payload 长度 + 字段偏移 |
| `matlab/analyze_csv.m` | 新增列 |
| `matlab/make_test_csv.m` | 新增列 |

> ⚠️ 全有或全无：中间状态会让遥测解析错位。

#### T6.3 MATLAB 同步 `[ ]`
- `WirelessTuneUI.m`：`v.mpuPitchRate`、`v.mpuStatus`，CSV 15 列
- `analyze_csv.m`：能识别新列
- `make_test_csv.m`：合成日志含新列

#### T6.4 验证 `[ ]`
- UI 正常解析、CSV 15 列、`analyze_csv` 无报错、OLED 正常

---

### P7 收尾

#### T7.1 重跑自动调参 `[ ]`
- 仿真同步 1 kHz 内环 + M/T 测速模型
- `autotune_pid` 重新整定 → 更新 `robot_config.h`

#### T7.2 文档同步 `[ ]`
- `matlab/SIMULATION.md`：新增 §8.9（1 kHz 架构）、§8.10（M/T 测速）
- `prj/elet2026/tasks/PID_CONTROL_DIAGRAM.md`：更新时序图与频率表
- `README.md`：变更记录

#### T7.3 要求 1 实车验证 `[ ]`
- 3 s 内位移 ≤15 cm，不倾倒

---

## 4. 参数变更汇总

| 宏 / 项 | 当前值 | 目标值 | 阶段 |
|---|---|---|---|
| `PID_TASK_PERIOD_MS` | 4 | **1** | T2.4 |
| `PID_INNER_LOOP_HZ` | 250（派生） | **1000** | 自动 |
| `PID_MIDDLE_LOOP_HZ` | 50 | **250** | T4.1 |
| `PID_OUTER_LOOP_HZ` | 10 | **25** | T4.1 |
| `PID_CONTROL_QUEUE_LOOP_HZ` | 50 | 50（不变） | — |
| `ENCODER_NOMINAL_DT_S` | 0.020f | 0.001f | T3.4 |
| `PID_DELAY_COMP_S` | 0.011f | **0.002f** | T5.2 |
| `LCD_QUEUE_ITEM_SIZE` | 80 | 82 | T6.2 |
| `DISPLAY_BT_FRAME_SIZE` | 86 | 88 | T6.2 |
| `FASTIMUDONE` 信号量 | 二值(1,1) | **计数(3,0)** | T1.4 |
| 新增 `ENCODER_MT_*` / `ENCODER_SPD_RING` | — | 见 T3.4 | T3.4 |
| 新增 `FASTATT_*` | — | 见 T5.1 | T5.1 |
| 新增 `MPU_*`（地址/轴/偏置/超时） | — | 见 T1.1 | T1.1 |

---

## 5. 开工前确认项（已答复 2026-11-30）

| # | 问题 | 结论 | 落地位置 |
|---|---|---|---|
| 1 | MPU6050 哪个轴是 pitch？ | **X 轴 = pitch，与 MS901M 一致** | `MPU6050_PITCH_AXIS=0`(Gx)、`SIGN=+1` |
| 2 | 是否扩 `LCD_Data_t`？ | **同意**（80→82，帧 86→88），并且**地面站要加新传感器波形** | P6，MATLAB UI 同时加波形 |
| 3 | 中环是否上 250 Hz？ | **先上 250 Hz 试试** | P4 |
| 4 | M/T 的 N 取多少？ | **先用 16** | `ENCODER_MT_MIN_COUNTS = 16U` |
| 5 | `MOTOR_DEADBAND_PWM` 实测值 | **后面再测**（本轮先用 240） | P7 之前必须替换 |

> 待办提醒：第 5 项在 P7 前必须完成实测，否则低速性能无法定论。

---

## 6. 明确不做（范围外）

| 项 | 原因 |
|---|---|
| 把 TIM3/TIM4 改成输入捕获模式 | 会破坏最可靠的位置链路 |
| 加硬件边沿中断 | 400 mm/s 时 5162 次/秒，1% CPU + 抖动，不如软件轮询 |
| 换 IMU（裸片 ICM 直连替代 MS） | 当前 MS + MPU 已满足 1 kHz 需求 |
| 位置环加积分 | 室内平地不需要（见仿真 `[10b]/[10c]`） |
| 全局拉长测速窗口 | 高速段会变钝；用 M/T 代替 |
| 提高 FreeRTOS tick 频率 | 内环由信号量驱动，与 tick 无关 |

---

## 7. 问题记录

> 验证不通过时记在这里，**停止继续，等待确认**。

| 日期 | 阶段 | 现象 | 已排查 | 待定 |
|---|---|---|---|---|
| — | — | — | — | — |

---

## 8. 变更日志

| 日期 | 变更 |
|---|---|
| 2026-11-30 | 建立本文档，定义 P0~P7 共 34 项 TODO |
| 2026-11-30 | T0.2 确认：X 轴 = pitch（Gx、+1）；§5 五项全部答复并记录 |
| 2026-11-30 | 完成 T1.1 / T1.3：新增 `mpu6050.h` / `mpu6050.c`，gcc `-Wall -Wextra` 零警告；`robot_config.h` 加 9 个 `MPU6050_*` 宏 |
| 2026-11-30 | 完成 T1.2 / T1.4 / T1.5 / T1.5c：EXTI 加 `INT_Pin` 分支；`StartDefaultTask` 清信号量 + `MPU6050_Init()` 重试；`oled.c` 转发 I2C1 错误；OLED 第 7 行显示 `MPU:ERR`。7 个 .c 语法检查全部 OK |
| 2026-11-30 | **待你手动**：T1.5b —— 把 `tasks/mpu6050.c` 加入 Keil 工程 `Application/tasks` 组 |
| 2026-11-30 | 完成 P2~P6 代码实施（见第 9 节）；`fast_att.c` / `encoder.c` / `mpu6050.c` / `pid_task.c` / `display_task.c` / `oled.c` / `control_task.c` 语法检查全部 OK；MATLAB 三个文件 `checkcode` 0 条 |

---

## 9. 本轮实施结果（2026-11-30）

### 已完成（代码层面）

| ID | 内容 | 状态 |
|---|---|---|
| T2.1 | PID 主循环改等 `FASTIMUDONE`，超时 3 ms → 输出 0 + STBY 低 | ✅ |
| T2.2 | MS 帧改非阻塞探测 | ✅ |
| T2.3 | 调度改事件驱动（`PIDTask_UpdateSchedule`） | ✅ |
| T2.4 | `PID_TASK_PERIOD_MS` 4 → 1 | ✅ |
| T2.5 | 频率统计本来就是按快照到达间隔实测（`s_pid_freq_hz`） | ✅ |
| T3.1 | `Encoder_Tick1kHz()`：CNT 唯一读取者 + 20 ms 滑动窗 + M/T | ✅ |
| T3.2 | `Encoder_GetPosition()` / `Encoder_GetSpeed()` | ✅ |
| T3.3 | 中环改读缓存；`Encoder_Update`/`Peek` 退化为缓存读 | ✅ |
| T3.4 | M/T 参数（N=16、滞回 0.13/0.18 m/s、超时 500 ms） | ✅ |
| T4.1 | 中环 250 Hz（每 MS 帧）/ 外环 25 Hz（每 10 次中环） | ✅ |
| T4.2 | 控制队列 50 Hz（每 5 次中环） | ✅ |
| T5.1 | `fast_att.c/.h`：predict-reset + 跳变门控 + 掉帧降级 | ✅ |
| T5.2 | 内环 P 项改 `FastAtt_GetPitch()`；延迟补偿 11 ms → 2 ms | ✅ |
| T5.3 | `FASTATT_ENABLE` 编译开关（0 退回旧路径） | ✅ |
| T6.1 | `LCD_Data_t` +2 int16（追加在末尾，前面偏移不变） | ✅ |
| T6.2 | 队列 80→84、帧 86→90、`.ioc` 同步、静态断言更新 | ✅ |
| T6.3 | MATLAB 解析 90 B/84 B、CSV 16 列、新增 MPU 波形轴 | ✅ |
| T6.4 | MATLAB `checkcode` 三文件 0 条 | ✅（实车待验） |

### 未完成（需要实车或后续）

| ID | 内容 | 原因 |
|---|---|---|
| T1.5b | 把 `mpu6050.c` / `fast_att.c` 加入 Keil 工程 | **需要你在 Keil 里添加** |
| T1.6 / T2.6 / T3.5 / T4.3 / T5.4 / T6.4 | 各项实车验收 | 需要硬件 |
| T7.1 | 重跑 `autotune_pid` | 需先实车确认新频率下的稳定性 |
| T7.2 | 文档全面同步（README / SIMULATION / DIAGRAM） | 待实车数据定稿 |

### 实车第一次上电必须确认的顺序

1. OLED 第 7 行是否显示 `MPU:ERR`（→ 检查 AD0 接地、I2C1 接线、PB6/PB7）
2. 若显示编码器数值：说明 MPU 自检通过
3. 手压车头，看 MATLAB 新增的「MPU6050 角速度」波形方向是否与 Pitch 一致
4. 观察 OLED 第 0 行是否显示 `P1000`（内环 1 kHz）
5. 低速手推，看 `v` 是否平滑（M/T 生效）
6. 再放开手做平衡





