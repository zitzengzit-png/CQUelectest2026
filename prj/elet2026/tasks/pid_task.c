/**
  ******************************************************************************
  * @file    pid_task.c
  * @brief   PID 任务：变量定义与函数实现。
  ******************************************************************************
  * @note    类型、宏、参数结构体与函数声明见 pid_task.h。
  ******************************************************************************
  */

/* 头文件包含 ----------------------------------------------------------------*/
#include <math.h>
#include <string.h>
#include "FreeRTOS.h"
#include "main.h"
#include "tim.h"
#include "dwt_time.h"
#include "pid_task.h"
#include "imu_task.h"
#include "encoder.h"
#include "fast_att.h"
#include "display_task.h"
#include "mpu6050.h"

/* FASTIMUDONE 由 freertos.c 创建，由 mpu6050.c 的 DMA 完成回调释放 */
extern osSemaphoreId_t FASTIMUDONEBinarySemHandle;
#include "tune_link.h"

/* 私有函数声明 --------------------------------------------------------------*/
static float PIDTask_Wrap180(float angle);
static void PIDTask_ResetYawReference(void);
static float PIDTask_GetYawRelative(void);
static void PIDTask_UpdateEncoderFeedback(void);
static void PIDTask_UpdateSchedule(uint8_t new_ms_frame);
static void PIDTask_UpdateTuningQueue(void);
static void PIDTask_ApplyParam(uint8_t id, float value);
static void PIDTask_UpdateDisplayQueue(void);
static void PIDTask_UpdateLoopTime(uint32_t start_cycles);
static void PIDTask_ResetOuterTimer(void);
static void PIDTask_SetMotorStandby(uint8_t enable);
static int32_t PIDTask_RoundToInt32(float value);
static int16_t PIDTask_ToInt16(float value);

/* 私有变量 ------------------------------------------------------------------*/
/* 三个控制器的参数实例 */
static PositionControllerParams_t s_position_params =
{
  .kp_distance = PID_POS_KP_DISTANCE,
  .kd_distance = PID_POS_KD_DISTANCE,
  .max_speed = PID_POS_MAX_SPEED_MPS,
  .position_start_m = 0.0f,
  .position_current_m = 0.0f
};

static SpeedControllerParams_t s_speed_params =
{
  .kp_speed = PID_SPEED_KP,
  .ki_speed = PID_SPEED_KI,
  .kd_speed = PID_SPEED_KD,
  .max_pitch = PID_SPEED_MAX_PITCH_DEG
};

static YawAngleControllerParams_t s_yaw_angle_params =
{
  .kp_angle = PID_YAW_ANGLE_KP,
  .kd_angle = PID_YAW_ANGLE_KD,
  .max_rate_dps = PID_YAW_MAX_RATE_DPS
};

static AttitudeControllerParams_t s_attitude_params =
{
  .kp_pitch = PID_ATT_KP_PITCH,
  .kd_pitch = PID_ATT_KD_PITCH,
  .ff_speed = PID_ATT_FF_SPEED,
  .kp_yaw_rate = PID_YAW_KP,
  .ki_yaw_rate = PID_YAW_KI,
  .max_pwm = PID_ATT_MAX_PWM,
  .max_diff_pwm = PID_ATT_MAX_DIFF_PWM,
  .max_yaw_integral = PID_YAW_MAX_INTEGRAL
};

/* 三个控制器的内部状态 */
static float s_position_last_distance_error = 0.0f;
static float s_speed_last_speed_error = 0.0f;
static float s_speed_integral = 0.0f;        /* 速度环积分（单位 m），抗饱和见 SpeedController_Update */
static float s_attitude_lean_ref_deg = PID_ATT_LEAN_REF_DEG;  /* 物理平衡角配平（可无线调） */
static float s_yaw_angle_last_error = 0.0f;
static float s_yaw_rate_integral = 0.0f;

/* yaw 相对角零点：进入位置/速度模式时锁存九轴 yaw */
static float s_yaw_zero_deg = 0.0f;

/* 当前状态，仅本文件可见 */
static PID_State_t s_pid_state = PID_STATE_STOP;

/*
 * POSITION 命令当拍强制外环标志：
 * 收到 POSITION 命令后，即使当前 tick 不是 10 Hz 外环时隙，也在本轮执行
 * 一次 PositionController_Update()。中环仍按 50 Hz 调度。
 */
static uint8_t s_force_position_outer = 0U;

/*
 * 多环调度已改为事件驱动（见 PIDTask_UpdateSchedule）：
 *   - 内环 1 kHz：每个 FASTIMUDONE 拍无条件执行；
 *   - 中环 250 Hz：每收到一个 MS 帧执行一次；
 *   - 外环 25 Hz：每 PID_OUTER_PER_MIDDLE(=10) 次中环一次；
 *   - 控制队列 50 Hz：每 PID_CONTROL_QUEUE_PER_MIDDLE(=5) 次中环一次。
 */

/*
 * Controlqueue 轮询计数器：每个 250 Hz 基础 tick 前进一格，0 时读取队列；
 * 250 / 5 = 50 Hz（20 ms）。计数器在所有状态下都运行，不随模式切换复位。
 */
/* 控制队列改为事件驱动（s_run_ctrl），旧的计数器已移除 */

/* 事件驱动调度标志（每个 1 kHz tick 由 PIDTask_UpdateSchedule 计算一次） */
static uint8_t  s_run_middle  = 0U;   /* 250 Hz：每个 MS 帧 */
static uint8_t  s_run_outer   = 0U;   /*  25 Hz：每 10 次中环 */
static uint8_t  s_run_ctrl    = 0U;   /*  50 Hz：每 5 次中环 */
static uint8_t  s_outer_div   = 0U;
static uint8_t  s_ctrl_div    = 0U;

/* 快路（MPU6050）存活计数：>0 说明 1 kHz 数据曾断流并触发了停机 */
static uint32_t s_fast_timeout_cnt = 0U;

/*
 * 实测 dt：DWT->CYCCNT 时间戳。
 * DWT 不可用时由 DWTTime_CalculateDt() 自动回退标称 dt。
 */
static uint32_t s_pid_last_inner_cycles = 0U;
static uint32_t s_pid_last_middle_cycles = 0U;
static uint32_t s_pid_last_outer_cycles = 0U;

/* 任务循环的 1 ms tick 时间戳，用于检测超过 DWT 32 位回绕周期的停顿 */
static uint32_t s_pid_last_loop_tick = 0U;

/* 慢环之间保持的输出，避免未到执行周期的环读到栈上临时变量 */
static float s_outer_target_speed = 0.0f;
static float s_middle_target_pitch = 0.0f;
static float s_middle_target_yaw_rate = 0.0f;

/* 任务输入（目标由 Controlqueue 写入，编码器反馈由 PID 内部读取） */
static PIDTask_Input_t s_pid_input;

/* OLED 调试快照 -------------------------------------------------------------*/
/* dataToLCDQueue 元素为 80 字节，直接按值发送完整 LCD_Data_t。 */
static LCD_Data_t s_lcd_snapshot;
static uint32_t s_lcd_sequence = 0U;
static uint32_t s_display_div_accum = 0U;
static uint32_t s_display_queue_drop_count = 0U;

/* 最近一次输出的左右 PWM，供显示任务观察 */
static int16_t s_pid_output_left = 0;
static int16_t s_pid_output_right = 0;

/* 最近一次 250 Hz PID 循环耗时 */
static uint16_t s_pid_loop_time_us = 0U;

/* PID 基础循环实际执行次数；displayTask 用它计算实际频率 */
static volatile uint32_t s_pid_run_count = 0U;

/* IMU 有效性/时间戳，用于显示 IMU 是否停更 */
static uint8_t s_imu_data_valid = 0U;
static uint32_t s_imu_last_timestamp_ms = 0U;

/* 无线调参回传状态 */
static uint16_t s_param_status = TUNE_STATUS_OK;
static uint16_t s_param_version = 0U;
static uint16_t s_param_seq = 0U;
static uint16_t s_param_id = 0U;

/* 对外函数 ------------------------------------------------------------------*/
/**
  * @brief  PID 任务入口。
  * @param  argument 任务参数（未使用）。
  * @retval 无
  */
void StartPIDTask(void *argument)
{
  (void)argument;

  PIDTask_Init();

  for (;;)
  {
    uint32_t loop_start_cycles;
    uint8_t  new_ms_frame;

    /*
     * 1 kHz 快路：由 MPU6050 的 DRDY(FASTIMUDONE) 驱动。
     * 若超过 PID_FAST_TIMEOUT_MS 仍拿不到信号量，说明快路传感器断流：
     * 立即输出 0 并关功率级（这是传感器存活检查，不是状态机超时）。
     */
    if (osSemaphoreAcquire(FASTIMUDONEBinarySemHandle,
                           pdMS_TO_TICKS(PID_FAST_TIMEOUT_MS)) != osOK)
    {
      s_fast_timeout_cnt++;
      PIDTask_WriteOutput(0.0f, 0.0f);
      PIDTask_SetMotorStandby(0U);
      continue;
    }

    s_pid_run_count++;
    loop_start_cycles = PIDTask_GetTimestamp();

    /* ① 编码器 1 kHz 采样：CNT 的唯一读取者（位置 + M/T 测速） */
    Encoder_Tick1kHz(loop_start_cycles);

    /* ② MS901M 帧（250 Hz）：非阻塞探测，有就解析 */
    new_ms_frame = 0U;
    if (osSemaphoreAcquire(IMUdatadoneBinarySemHandle, 0U) == osOK)
    {
      (void)IMU_Parse();
      PIDTask_UpdateIMU();
      new_ms_frame = 1U;

      /*
       * ③ 外推锚点：MS 的角度对应的是"更早"的时刻，先用固有延迟把它推到
       *    当前时刻再锚定，之后由 MPU 角速度积分到下一个 MS 帧。
       */
      FastAtt_OnMsFrame(s_pid_input.current_pitch +
                        s_pid_input.current_pitch_rate * PID_DELAY_COMP_LEGACY_S,
                        PIDTask_GetTimestamp());
    }

    /* 检测任务停顿是否超过 DWT 32 位回绕保护窗口 */
    PIDTask_CheckTimestampOverflow();

    /* ④ 事件驱动调度：中环 250 Hz / 外环 25 Hz / 控制队列 50 Hz */
    PIDTask_UpdateSchedule(new_ms_frame);

    /* 调参帧：跟中环节拍读取（1 深队列，满即覆盖） */
    if (s_run_middle != 0U)
    {
      PIDTask_UpdateTuningQueue();
    }

    /* 控制命令：50 Hz；先更新状态/目标，再由下面的 switch 进入新状态 */
    PIDTask_UpdateControlQueue();

    switch (s_pid_state)
    {
      case PID_STATE_POSITION:
        PIDTask_StatePosition();
        break;

      case PID_STATE_SPEED:
        PIDTask_StateSpeed();
        break;

      case PID_STATE_ATTITUDE:
        PIDTask_StateAttitude();
        break;

      case PID_STATE_STOP:
        PIDTask_StateStop();
        break;

      default:
        PIDTask_StateStop();
        break;
    }

    /* 记录本轮耗时，并按 50 Hz 向显示/遥测任务发送快照 */
    PIDTask_UpdateLoopTime(loop_start_cycles);
    PIDTask_UpdateDisplayQueue();
  }
}

/* ========================================================================== */
/*                              以下为函数实现                                */
/* ========================================================================== */


/*
 * 功能：PID 任务的一次性初始化（输入清零、三个控制器复位、调度计数器清零、
 *       DWT 实测 dt 时钟初始化）
 * 输入：无
 * 输出：无
 */
void PIDTask_Init(void)
{
  s_pid_state = PID_STATE_STOP;
  s_force_position_outer = 0U;
  PIDTask_SetMotorStandby(0U);
  s_pid_last_loop_tick = osKernelGetTickCount();

  (void)memset(&s_pid_input, 0, sizeof(s_pid_input));

  s_position_params.position_start_m = 0.0f;
  s_position_params.position_current_m = 0.0f;

  YawAngleController_Reset();
  s_yaw_zero_deg = 0.0f;
  s_pid_input.target_pitch = 0.0f;
  s_pid_input.target_yaw_angle = 0.0f;
  s_pid_input.target_yaw_rate = 0.0f;

  PIDTask_ResetLoopCounter();
  FastAtt_Init();

  PIDTask_InitHighResClock();
  PIDTask_ResetLoopTimers();

  s_outer_target_speed = 0.0f;
  s_middle_target_pitch = 0.0f;
  s_middle_target_yaw_rate = 0.0f;

  PositionController_Start();
  SpeedController_Reset();
  AttitudeController_Reset();

  /* OLED 调试快照与运行统计初始化 */
  (void)memset(&s_lcd_snapshot, 0, sizeof(s_lcd_snapshot));
  s_lcd_sequence = 0U;
  s_display_div_accum = 0U;
  s_display_queue_drop_count = 0U;
  s_pid_output_left = 0;
  s_pid_output_right = 0;
  s_pid_loop_time_us = 0U;
  s_pid_run_count = 0U;
  s_imu_data_valid = 0U;
  s_imu_last_timestamp_ms = 0U;

  s_param_status = TUNE_STATUS_OK;
  s_param_version = 0U;
  s_param_seq = 0U;
  s_param_id = 0U;
}

/*
 * 功能：在 PID 任务上下文读取编码器并更新共模位置(m)/速度(m/s)
 * 输入：无
 * 输出：无
 *
 * 说明：速度样本只由这里产生（50 Hz 中环调用），一次调用消费一个完整窗口的
 *       计数。进入/更新位置模式时不能用它来锁存起点 —— 那样会和中环落在同一个
 *       4 ms tick 内，产生一次“0 速度”的假样本；那条路径用
 *       Encoder_PeekCommonPosition()。
 *       其他任务不得调用 Encoder_Update()。
 */
static void PIDTask_UpdateEncoderFeedback(void)
{
  float position_m;
  float speed_mps;

  Encoder_Update(&position_m, &speed_mps);
  s_pid_input.current_position = position_m;
  s_pid_input.current_speed = speed_mps;
}

/*
 * 功能：从 IMU 驱动读取最新解析结果并更新 pitch / pitch_rate / yaw_rate / yaw_angle
 * 输入：无
 * 输出：无
 */
void PIDTask_UpdateIMU(void)
{
  IMU_Data_t data;

  IMU_GetData(&data);

  s_imu_data_valid = data.valid;

  if (data.valid != 0U)
  {
    s_imu_last_timestamp_ms = data.timestamp_ms;
    s_pid_input.current_pitch = data.pitch_deg;
    s_pid_input.current_pitch_rate = data.pitch_rate_dps;
    s_pid_input.current_yaw_rate = data.yaw_rate_dps;
    s_pid_input.current_yaw_angle = data.yaw_deg;
  }
}

/*
 * 功能：按参数 ID 写入对应的运行时 PID 参数
 * 输入：id —— TUNE_PARAM_*；value —— 已校验值
 * 输出：无
 */
static void PIDTask_ApplyParam(uint8_t id, float value)
{
  switch (id)
  {
    case TUNE_PARAM_KP_DISTANCE:
      s_position_params.kp_distance = value;
      break;
    case TUNE_PARAM_KD_DISTANCE:
      s_position_params.kd_distance = value;
      break;
    case TUNE_PARAM_MAX_SPEED:
      s_position_params.max_speed = value;
      break;
    case TUNE_PARAM_KP_SPEED:
      s_speed_params.kp_speed = value;
      break;
    case TUNE_PARAM_KD_SPEED:
      s_speed_params.kd_speed = value;
      break;
    case TUNE_PARAM_MAX_PITCH:
      s_speed_params.max_pitch = value;
      break;
    case TUNE_PARAM_KP_ANGLE:
      s_yaw_angle_params.kp_angle = value;
      break;
    case TUNE_PARAM_KD_ANGLE:
      s_yaw_angle_params.kd_angle = value;
      break;
    case TUNE_PARAM_MAX_RATE:
      s_yaw_angle_params.max_rate_dps = value;
      break;
    case TUNE_PARAM_KP_PITCH:
      s_attitude_params.kp_pitch = value;
      break;
    case TUNE_PARAM_KD_PITCH:
      s_attitude_params.kd_pitch = value;
      break;
    case TUNE_PARAM_KP_YAW_RATE:
      s_attitude_params.kp_yaw_rate = value;
      break;
    case TUNE_PARAM_KI_YAW_RATE:
      s_attitude_params.ki_yaw_rate = value;
      break;
    case TUNE_PARAM_MAX_PWM:
      s_attitude_params.max_pwm = value;
      break;
    case TUNE_PARAM_MAX_DIFF_PWM:
      s_attitude_params.max_diff_pwm = value;
      break;
    case TUNE_PARAM_MAX_YAW_INTEGRAL:
      s_attitude_params.max_yaw_integral = value;
      break;
    case TUNE_PARAM_LEAN_REF:
      s_attitude_lean_ref_deg = value;
      break;
    case TUNE_PARAM_KI_SPEED:
      s_speed_params.ki_speed = value;
      if (value <= 0.0f)
      {
        s_speed_integral = 0.0f;   /* 关闭积分时立即清状态，避免再开启时带旧积分 */
      }
      break;
    default:
      break;
  }
}

/*
 * 功能：10 Hz 取 controlTask 校验后的参数消息并原子应用
 * 输入：无
 * 输出：无
 */
static void PIDTask_UpdateTuningQueue(void)
{
  TunePidMsg_t message;
  uint8_t i;

  if (TuneLink_ReceivePidMessage(&message) == 0U)
  {
    return;
  }

  s_param_seq = message.seq;

  if (message.status != TUNE_STATUS_OK)
  {
    s_param_status = message.status;
    return;
  }

  if (message.count > TUNE_MAX_PARAMS)
  {
    s_param_status = TUNE_STATUS_BAD_COUNT;
    return;
  }

  for (i = 0U; i < message.count; i++)
  {
    if (TuneLink_ParamIsValid(message.params[i].id,
                              message.params[i].value) == 0U)
    {
      s_param_status = TUNE_STATUS_BAD_PARAM_RANGE;
      s_param_id = message.params[i].id;
      return;
    }
  }

  for (i = 0U; i < message.count; i++)
  {
    PIDTask_ApplyParam(message.params[i].id, message.params[i].value);
    s_param_id = message.params[i].id;
  }

  /* 参数改变后清掉相关 D/I 历史，避免微分冲击/积分残留 */
  PositionController_ResetDerivative();
  SpeedController_Reset();
  YawAngleController_Reset();
  AttitudeController_Reset();
  s_force_position_outer = 1U;

  s_param_status = TUNE_STATUS_OK;
  s_param_version++;
}

/*
 * 功能：按 50 Hz 轮询 Controlqueue，并在状态机之前更新状态/目标
 * 输入：无
 * 输出：无
 */
void PIDTask_UpdateControlQueue(void)
{
  /* 50 Hz：由事件调度在每 5 次中环时置位 */
  if (s_run_ctrl != 0U)
  {
    PIDTask_ProcessControlQueue();
  }
}

/*
 * 功能：启动共享的 DWT CYCCNT 周期计数器（幂等）
 * 输入：无
 * 输出：无
 */
void PIDTask_InitHighResClock(void)
{
  DWTTime_Init();
}

/*
 * 功能：返回当前 DWT 周期计数；DWT 不可用时返回 0
 * 输入：无
 * 输出：当前 CYCCNT
 */
uint32_t PIDTask_GetTimestamp(void)
{
  return DWTTime_GetCycles();
}

/*
 * 功能：读取 PID 基础循环实际执行次数
 * 输入：无
 * 输出：运行计数（32 位，displayTask 用差值计算频率）
 */
uint32_t PIDTask_GetRunCount(void)
{
  return s_pid_run_count;
}

/*
 * 功能：用两个 DWT 时间戳计算实际 dt
 * 输入：now —— 当前 CYCCNT；
 *       last_cycles —— 上一次该环的 CYCCNT，函数内更新；
 *       nominal_dt —— DWT 不可用或周期为 0 时的标称 dt；
 *       max_dt —— 防止任务长时间停顿造成 dt 过大的上限
 * 输出：实际 dt（s）
 */
float PIDTask_CalculateDt(uint32_t now, uint32_t *last_cycles,
                          float nominal_dt, float max_dt)
{
  return DWTTime_CalculateDt(now, last_cycles, nominal_dt, max_dt);
}

/*
 * 功能：把三个环的时间戳回退到各自一个标称周期前
 *       这样模式切换后的第一次执行不会因为 dt≈0 导致微分项异常
 * 输入：无
 * 输出：无
 */
void PIDTask_ResetLoopTimers(void)
{
  uint32_t now;
  uint32_t cycles_per_ms;

  if ((DWTTime_IsReady() == 0U) || (SystemCoreClock == 0U))
  {
    s_pid_last_inner_cycles = 0U;
    s_pid_last_middle_cycles = 0U;
    s_pid_last_outer_cycles = 0U;
    return;
  }

  now = DWTTime_GetCycles();
  cycles_per_ms = SystemCoreClock / 1000U;

  s_pid_last_inner_cycles = now - (cycles_per_ms * PID_TASK_PERIOD_MS);
  s_pid_last_middle_cycles = now - (cycles_per_ms * PID_MIDDLE_PERIOD_MS);
  s_pid_last_outer_cycles = now - (cycles_per_ms * PID_OUTER_PERIOD_MS);
}

/*
 * 功能：把位置外环时间戳回退一个标称周期
 * 输入：无
 * 输出：无
 *
 * 用于 POSITION 命令强制外环立即执行的场合：避免距离上一次 10 Hz 外环很近时
 * 用很小的 dt 计算位置 PD 的微分项。
 */
static void PIDTask_ResetOuterTimer(void)
{
  uint32_t now;
  uint32_t cycles_per_ms;

  if ((DWTTime_IsReady() == 0U) || (SystemCoreClock == 0U))
  {
    s_pid_last_outer_cycles = 0U;
    return;
  }

  now = DWTTime_GetCycles();
  cycles_per_ms = SystemCoreClock / 1000U;
  s_pid_last_outer_cycles = now - (cycles_per_ms * PID_OUTER_PERIOD_MS);
}

/*
 * 功能：用 1 ms FreeRTOS tick 检测任务循环停顿是否超过 DWT 32 位回绕窗口
 *       超过时重置三个环的时间戳，避免使用回绕后的错误差值
 * 输入：无
 * 输出：无
 */
void PIDTask_CheckTimestampOverflow(void)
{
  uint32_t now_tick = osKernelGetTickCount();

  if ((now_tick - s_pid_last_loop_tick) >
      pdMS_TO_TICKS(PID_DT_OVERFLOW_GUARD_MS))
  {
    PIDTask_ResetLoopTimers();
  }

  s_pid_last_loop_tick = now_tick;
}

/*
 * 功能：事件驱动调度——由"本拍是否收到 MS 帧"决定中环/外环/控制队列是否执行
 * 输入：new_ms_frame —— 1 = 本拍收到了新的 MS901M 帧
 * 输出：无（更新 s_run_middle / s_run_outer / s_run_ctrl）
 *
 * 说明：
 *   中环 250 Hz = 每个 MS 帧一次；
 *   外环  25 Hz = 每 PID_OUTER_PER_MIDDLE(=10) 次中环一次；
 *   控制队列 50 Hz = 每 PID_CONTROL_QUEUE_PER_MIDDLE(=5) 次中环一次。
 *   内环不在本函数里，每个 1 kHz 拍无条件执行。
 */
static void PIDTask_UpdateSchedule(uint8_t new_ms_frame)
{
  s_run_middle = 0U;
  s_run_outer  = 0U;
  s_run_ctrl   = 0U;

  if (new_ms_frame == 0U)
  {
    return;
  }

  s_run_middle = 1U;

  if (s_outer_div == 0U)
  {
    s_run_outer = 1U;
  }
  s_outer_div = (uint8_t)((s_outer_div + 1U) % PID_OUTER_PER_MIDDLE);

  if (s_ctrl_div == 0U)
  {
    s_run_ctrl = 1U;
  }
  s_ctrl_div = (uint8_t)((s_ctrl_div + 1U) % PID_CONTROL_QUEUE_PER_MIDDLE);
}

/*
 * 功能：把调度分频计数器清零（模式切换后从"立即执行外环/队列"开始）
 * 输入：无
 * 输出：无
 */
void PIDTask_ResetLoopCounter(void)
{
  s_outer_div = 0U;
  s_ctrl_div  = 0U;
}

/*
 * 功能：位置模式调度：外环 10 Hz -> 中环 50 Hz -> 内环 250 Hz
 * 输入：无（从 s_pid_input 读取目标与反馈）
 * 输出：无（更新左右 PWM）
 */
void PIDTask_StatePosition(void)
{
  uint8_t force_outer = s_force_position_outer;

  s_force_position_outer = 0U;

  /*
   * 外环 25 Hz：由事件调度置位；若本拍刚收到 POSITION 命令
   * （force_outer=1），无条件立即执行一次，保证换段立刻响应。
   */
  if ((force_outer != 0U) || (s_run_outer != 0U))
  {
    PIDTask_PositionOuterLoop();
  }

  /* 中环 250 Hz：每个 MS 帧一次；必须在外环之后 */
  if (s_run_middle != 0U)
  {
    PIDTask_PositionMiddleLoop();
  }

  /* 内环 1 kHz：每个快路 tick 都执行 */
  PIDTask_AttitudeInnerLoop();
}

/*
 * 功能：速度模式调度：中环 250 Hz -> 内环 1 kHz（跳过位置外环）
 * 输入：无（从 s_pid_input 读取目标与反馈）
 * 输出：无（更新左右 PWM）
 */
void PIDTask_StateSpeed(void)
{
  /* 中环 250 Hz：每个 MS 帧一次 */
  if (s_run_middle != 0U)
  {
    PIDTask_SpeedMiddleLoop();
  }

  /* 内环 1 kHz：每个快路 tick 都执行 */
  PIDTask_AttitudeInnerLoop();
}

/*
 * 功能：姿态模式调度：只运行内环 250 Hz，方便直接给目标 Pitch/yaw rate 调参
 * 输入：无（目标来自 Controlqueue 模式 11）
 * 输出：无（更新左右 PWM）
 */
void PIDTask_StateAttitude(void)
{
  s_middle_target_pitch = PID_Clamp(s_pid_input.target_pitch,
                                    PID_ATT_TARGET_PITCH_MAX_DEG);
  s_middle_target_yaw_rate = PID_Clamp(s_pid_input.target_yaw_rate,
                                       PID_YAW_MAX_RATE_DPS);

  PIDTask_AttitudeInnerLoop();
}

/*
 * 功能：位置外环（10 Hz）：共模位置 PD -> 目标直行速度
 * 输入：无（从 s_pid_input 读取目标距离 m 与编码器共模位置 m）
 * 输出：无（更新 s_outer_target_speed，m/s）
 */
void PIDTask_PositionOuterLoop(void)
{
  uint32_t now = PIDTask_GetTimestamp();
  float dt = PIDTask_CalculateDt(now, &s_pid_last_outer_cycles,
                                 PID_OUTER_DT_S, PID_OUTER_DT_MAX_S);

  s_position_params.position_current_m = s_pid_input.current_position;

  PositionController_Update(&s_position_params,
                            s_pid_input.target_distance,
                            dt,
                            &s_outer_target_speed);
}

/*
 * 功能：位置模式中环（50 Hz）：共模速度 PD -> 目标倾角；
 *       目标 yaw 角 PD -> 目标 yaw rate（高频角度环放在中环）
 * 输入：无（使用 s_outer_target_speed、目标 yaw 与 IMU yaw 相对角）
 * 输出：无（更新 s_middle_target_pitch / s_middle_target_yaw_rate）
 */
void PIDTask_PositionMiddleLoop(void)
{
  PIDTask_UpdateEncoderFeedback();

  uint32_t now = PIDTask_GetTimestamp();
  float dt = PIDTask_CalculateDt(now, &s_pid_last_middle_cycles,
                                 PID_MIDDLE_DT_S, PID_MIDDLE_DT_MAX_S);

  SpeedController_Update(&s_speed_params,
                         s_outer_target_speed,
                         s_pid_input.current_speed,
                         dt,
                         &s_middle_target_pitch);

  YawAngleController_Update(&s_yaw_angle_params,
                            s_pid_input.target_yaw_angle,
                            PIDTask_GetYawRelative(),
                            dt,
                            &s_middle_target_yaw_rate);
}

/*
 * 功能：速度模式中环（50 Hz）：共模速度 PD -> 目标倾角；value2 直接作为目标 yaw rate
 * 输入：无（目标 yaw rate 已在 ProcessControlQueue 中按 1°/s 换算并限幅）
 * 输出：无（更新 s_middle_target_pitch / s_middle_target_yaw_rate）
 *
 * 速度模式不使用 yaw 零点，也不做 yaw 角度环。
 */
void PIDTask_SpeedMiddleLoop(void)
{
  PIDTask_UpdateEncoderFeedback();

  uint32_t now = PIDTask_GetTimestamp();
  float dt = PIDTask_CalculateDt(now, &s_pid_last_middle_cycles,
                                 PID_MIDDLE_DT_S, PID_MIDDLE_DT_MAX_S);

  SpeedController_Update(&s_speed_params,
                         s_pid_input.target_speed,
                         s_pid_input.current_speed,
                         dt,
                         &s_middle_target_pitch);

  s_middle_target_yaw_rate = PID_Clamp(s_pid_input.target_yaw_rate,
                                       PID_YAW_MAX_RATE_DPS);
}

/*
 * 功能：内环（250 Hz）：姿态 PD + yaw rate PI -> 左右 PWM 输出
 * 输入：无（使用中环保持的目标倾角/目标 yaw rate，以及 s_pid_input 的反馈）
 * 输出：无（更新左右 PWM）
 */
void PIDTask_AttitudeInnerLoop(void)
{
  uint32_t now = PIDTask_GetTimestamp();
  float dt = PIDTask_CalculateDt(now, &s_pid_last_inner_cycles,
                                 PID_INNER_DT_S, PID_INNER_DT_MAX_S);
  float pitch_used;
  float rate_used;
  float pwm_left;
  float pwm_right;
  float target_pitch;

  /*
   * 角速度来源：优先用 MPU6050 的 **1 kHz 快路**；MPU 未就绪时退回 MS901M 的 250 Hz，
   * 保证传感器降级后仍有阻尼项（不会因为没有 D 项而直接倒下）。
   */
  rate_used = MPU6050_GetPitchRateDps();
  if (MPU6050_IsReady() == 0U)
  {
    rate_used = s_pid_input.current_pitch_rate;
  }

#if (FASTATT_ENABLE != 0U)
  /*
   * 快路外推：用 1 kHz 角速度把"上一帧 MS 角度"推到当前时刻。
   * 锚点时已补偿 MS 链路的固有延迟，这里不再重复补偿。
   */
  FastAtt_OnGyro(rate_used, now);
  pitch_used = FastAtt_GetPitch();
#else
  /*
   * 旧路径：直接用 MS 角度 + 陀螺外推补全链路延迟（约 11 ms）。
   */
  pitch_used = s_pid_input.current_pitch +
               s_pid_input.current_pitch_rate * PID_DELAY_COMP_LEGACY_S;
#endif

  /*
   * 物理平衡角（俯仰配平）：**所有模式**都以它为内环零点。
   *
   * 姿态环负责把车维持在这个角度上，所以偏移必须加在姿态环的目标里，
   * 而不是只在外环出口加。否则 ATTITUDE(0,0) 会变成"压到物理水平"，
   * 车必然朝一侧加速跑掉——用 ATTITUDE 调内环时就永远看到漂移。
   *
   * 语义：所有目标角都以"平衡角"为 0 点
   *   ATTITUDE(0,0)      = 保持平衡角（原地站住）
   *   ATTITUDE(5,0)      = 在平衡角基础上再前倾 5°
   *   POSITION/SPEED 的中间环输出仍是"相对平衡角的修正量"
   */
  target_pitch = s_middle_target_pitch + s_attitude_lean_ref_deg;

  AttitudeController_Update(&s_attitude_params,
                            target_pitch,
                            pitch_used,
                            rate_used,
                            s_middle_target_yaw_rate,
                            s_pid_input.current_yaw_rate,
                            s_pid_input.current_speed,
                            dt,
                            &pwm_left,
                            &pwm_right);

  PIDTask_WriteOutput(pwm_left, pwm_right);
}

/*
 * 功能：STOP 状态处理，输出关闭；Controlqueue 由任务主循环按 50 Hz 轮询
 * 输入：无
 * 输出：无
 */
void PIDTask_StateStop(void)
{
  PIDTask_WriteOutput(0.0f, 0.0f);
  PIDTask_SetMotorStandby(0U);
}

/*
 * 功能：检查 Controlqueue，读取新命令并设置下一状态与目标值；
 *       由 PIDTask_UpdateControlQueue() 按 50 Hz 调用
 * 输入：无
 * 输出：无（更新 s_pid_state 与 s_pid_input）
 */
void PIDTask_ProcessControlQueue(void)
{
  uint64_t message;
  uint8_t mode;
  int16_t value1;
  int16_t value2;
  float yaw_delta_deg;

  if (ControlqueueHandle == NULL)
  {
    return;
  }

  /* 在首帧有效 IMU 数据之前不要锁存 yaw 零点 */
  if (IMU_IsReady() == 0U)
  {
    return;
  }

  if (osMessageQueueGetCount(ControlqueueHandle) == 0U)
  {
    /*
     * 队列为空时直接返回，但保留 s_pid_state、目标值和 position_start_m。
     * 因此收到一次 POSITION 命令后会持续执行位置控制（外环 10 Hz、中环 50 Hz、
     * 内环 250 Hz），直到新的 STOP/SPEED/ATTITUDE/POSITION 命令到来。
     */
    return;
  }

  /* CubeMX 队列项为 6 字节；STM32 小端，uint64_t 的低 6 字节即 48 位消息 */
  message = 0U;
  if (osMessageQueueGet(ControlqueueHandle, &message, NULL, 0U) != osOK)
  {
    return;
  }

  mode = (uint8_t)((message >> 46) & 0x3U);
  value1 = (int16_t)((message >> 16) & 0xFFFFU);
  value2 = (int16_t)(message & 0xFFFFU);

  /* value2: 相对当前角度的转向增量，单位 0.1°，逆时针为正 */
  yaw_delta_deg = (float)value2 * PID_CONTROL_YAW_UNIT_DEG;

  switch (mode)
  {
    case CONTROL_MODE_STOP:
    default:
      s_position_params.position_current_m = s_pid_input.current_position;
      PositionController_Start();
      SpeedController_Reset();
      AttitudeController_Reset();
      YawAngleController_Reset();

      s_outer_target_speed = 0.0f;
      s_middle_target_pitch = 0.0f;
      s_middle_target_yaw_rate = 0.0f;
      s_pid_input.target_pitch = 0.0f;
      s_pid_input.target_yaw_angle = 0.0f;
      s_pid_input.target_yaw_rate = 0.0f;
      s_yaw_zero_deg = 0.0f;
      s_force_position_outer = 0U;

      PIDTask_ResetLoopCounter();
      PIDTask_ResetLoopTimers();
      s_pid_state = PID_STATE_STOP;
      break;

    case CONTROL_MODE_POSITION:
      /* value1 = 共模位移毫米；value2 = 相对位置模式零点的目标角（0.1°） */
      s_pid_input.target_distance =
          (float)value1 * PID_CONTROL_DISTANCE_UNIT_M;

      if (s_pid_state != PID_STATE_POSITION)
      {
        /* 第一次进入位置模式：以当前九轴 yaw 为零点 */
        PIDTask_ResetYawReference();
      }

      /*
       * 同一位置模式内：新命令直接覆盖目标角，零点保持第一次进入时的值。
       * 例：当前目标 30°，新命令 90° -> 目标就是相对首次零点的 90°，
       * 不是 30°+90°，也不是当前实测+90°。
       */
      s_pid_input.target_yaw_angle = yaw_delta_deg;

      PIDTask_StartPositionMode();
      break;

    case CONTROL_MODE_ATTITUDE:
      /* 姿态模式：value1 = 目标 Pitch（0.1°），value2 = 目标 yaw rate（1°/s） */
      s_pid_input.target_pitch =
          (float)value1 * PID_CONTROL_PITCH_UNIT_DEG;
      s_pid_input.target_yaw_rate =
          (float)value2 * PID_CONTROL_YAW_RATE_UNIT_DPS;

      if (s_pid_state != PID_STATE_ATTITUDE)
      {
        AttitudeController_Reset();
        PIDTask_ResetLoopTimers();
      }

      s_middle_target_pitch = PID_Clamp(s_pid_input.target_pitch,
                                        PID_ATT_TARGET_PITCH_MAX_DEG);
      s_middle_target_yaw_rate = PID_Clamp(s_pid_input.target_yaw_rate,
                                           PID_YAW_MAX_RATE_DPS);
      s_force_position_outer = 0U;
      s_pid_state = PID_STATE_ATTITUDE;
      break;

    case CONTROL_MODE_SPEED:
      /* value1 = 目标共模速度，单位 mm/s */
      s_pid_input.target_speed =
          (float)value1 * PID_CONTROL_SPEED_UNIT_MPS;

      /* 速度模式：value2 = 目标 yaw rate，单位 1°/s；不使用 yaw 零点 */
      s_pid_input.target_yaw_rate =
          (float)value2 * PID_CONTROL_YAW_RATE_UNIT_DPS;

      if (s_pid_state != PID_STATE_SPEED)
      {
        SpeedController_Reset();
        AttitudeController_Reset();

        s_middle_target_pitch = 0.0f;

        PIDTask_ResetLoopCounter();
        PIDTask_ResetLoopTimers();
      }

      s_middle_target_yaw_rate = PID_Clamp(s_pid_input.target_yaw_rate,
                                           PID_YAW_MAX_RATE_DPS);
      s_force_position_outer = 0U;
      s_pid_state = PID_STATE_SPEED;
      break;
  }
}

/*
 * 功能：进入/更新位置控制模式（锁存共模编码器起点；当拍强制位置外环；
 *       从其他模式切入时复位中环/内环、调度计数器和 dt 时间戳；
 *       yaw 零点由 ProcessControlQueue 处理）
 * 输入：无
 * 输出：无（切换到 PID_STATE_POSITION）
 */
void PIDTask_StartPositionMode(void)
{
  float position_m;

  /*
   * 锁存起点时只读位置、不更新速度。
   * Encoder_Update() 会消费这段时间的计数并产出一个速度样本；若它在同一个
   * 4 ms tick 内被调用两次（本函数 + 50 Hz 中环），第二次的增量是 0、dt 退化
   * 为标称 20 ms，就会注入一个假 0 速度（ff_speed = 6207 时约 2.5k 计数的
   * 共模冲击）。因此这里用 Encoder_PeekCommonPosition()，速度只由中环更新。
   */
  Encoder_PeekCommonPosition(&position_m);
  s_position_params.position_current_m = position_m;
  s_pid_input.current_position = position_m;

  if (s_pid_state != PID_STATE_POSITION)
  {
    SpeedController_Reset();
    AttitudeController_Reset();

    s_outer_target_speed = 0.0f;
    s_middle_target_pitch = 0.0f;
    s_middle_target_yaw_rate = 0.0f;

    PIDTask_ResetLoopCounter();
    PIDTask_ResetLoopTimers();
  }

  PositionController_Start();
  PIDTask_ResetOuterTimer();
  s_force_position_outer = 1U;
  s_pid_state = PID_STATE_POSITION;
}

/*
 * 功能：设置电机驱动 STBY 电平
 * 输入：enable —— 1 = 使能，0 = 待机
 * 输出：无
 *
 * TB6612 类驱动：STBY=1 正常工作，STBY=0 待机/输出高阻。
 */
static void PIDTask_SetMotorStandby(uint8_t enable)
{
  GPIO_PinState level;

  level = (enable != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;

  /* 如果驱动芯片极性相反，只改 robot_config.h 的两个宏即可 */
  if ((enable != 0U) && (MOTOR_STBY_ENABLE_LEVEL == 0U))
  {
    level = GPIO_PIN_RESET;
  }
  else if ((enable == 0U) && (MOTOR_STBY_STOP_LEVEL != 0U))
  {
    level = GPIO_PIN_SET;
  }

  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, level);
}

/*
 * 功能：减速箱静摩擦前馈补偿（加性 + 平滑符号函数）
 * 输入：pwm —— 有符号 PWM 指令（正 = 正转，负 = 反转）
 * 输出：pwm + MOTOR_DEADBAND_PWM * tanh(pwm / MOTOR_DEADBAND_SMOOTH_EPS)，
 *       限幅到 ±PID_ATT_MAX_PWM；pwm == 0 时 tanh(0) = 0，输出保持 0（短路刹车）
 * 说明：
 *   - 用"加"而不是"抬到最小值"：静摩擦是一份恒定的阻力矩，必须被抵消掉，
 *     剩余部分才是净转矩；若只是"抬到 170"，小指令刚好被摩擦吃掉，轮子仍不动。
 *   - 用 tanh 而不是 sign：sign 在 0 处跳变，指令穿零时输出在 ±170 之间来回跳
 *     （嗒嗒抖）；tanh 在 |pwm| ≈ eps 附近平滑过渡。
 */
static float PIDTask_ApplyDeadband(float pwm)
{
#if (MOTOR_DEADBAND_COMP_ENABLE != 0U)
  float eps = MOTOR_DEADBAND_SMOOTH_EPS;

  if (eps < 1.0f)
  {
    eps = 1.0f;   /* 防除零：eps 越小越接近硬 sign */
  }

  pwm += MOTOR_DEADBAND_PWM * tanhf(pwm / eps);
  pwm = PID_Clamp(pwm, PID_ATT_MAX_PWM);
#endif
  return pwm;
}

/*
 * 功能：把有符号 PWM 转为方向 + 比较值，调用 SETPWM 输出
 * 输入：pwm_left / pwm_right —— 左右电机 PWM（正 = 正转，负 = 反转）
 * 输出：无
 */
void PIDTask_WriteOutput(float pwm_left, float pwm_right)
{
  uint16_t compare_left;
  uint16_t compare_right;
  uint8_t forward_left;
  uint8_t forward_right;

  /* 非 STOP 模式自动使能驱动芯片；STOP 由 PIDTask_StateStop 拉低 STBY */
  if (s_pid_state != PID_STATE_STOP)
  {
    PIDTask_SetMotorStandby(1U);
  }

  /* 静摩擦死区补偿：放在方向判定之前，保证小幅指令也能真正推动轮子 */
  pwm_left  = PIDTask_ApplyDeadband(pwm_left);
  pwm_right = PIDTask_ApplyDeadband(pwm_right);

  forward_left = (pwm_left >= 0.0f) ? 1U : 0U;
  forward_right = (pwm_right >= 0.0f) ? 1U : 0U;

  compare_left = (uint16_t)((pwm_left >= 0.0f) ? pwm_left : -pwm_left);
  compare_right = (uint16_t)((pwm_right >= 0.0f) ? pwm_right : -pwm_right);

  /* 保存限幅后的有符号 PWM 供 LCD 观察 */
  s_pid_output_left = PIDTask_ToInt16(PID_Clamp(pwm_left, PID_ATT_MAX_PWM));
  s_pid_output_right = PIDTask_ToInt16(PID_Clamp(pwm_right, PID_ATT_MAX_PWM));

  SETPWM(1U, forward_left, compare_left);   /* 左轮 */
  SETPWM(0U, forward_right, compare_right); /* 右轮 */
}


/*
 * 功能：浮点四舍五入到 int32
 * 输入：value —— 浮点值
 * 输出：四舍五入后的 int32
 */
static int32_t PIDTask_RoundToInt32(float value)
{
  return (int32_t)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

/*
 * 功能：浮点四舍五入并饱和到 int16
 * 输入：value —— 浮点值
 * 输出：饱和后的 int16
 */
static int16_t PIDTask_ToInt16(float value)
{
  int32_t result = PIDTask_RoundToInt32(value);

  if (result > 32767)
  {
    result = 32767;
  }
  else if (result < -32768)
  {
    result = -32768;
  }

  return (int16_t)result;
}

/*
 * 功能：记录一次 PID 250 Hz 循环的 DWT 耗时
 * 输入：start_cycles —— 循环开始时的 DWT CYCCNT
 * 输出：无
 */
static void PIDTask_UpdateLoopTime(uint32_t start_cycles)
{
  uint32_t elapsed_cycles;
  uint32_t elapsed_us;

  if (DWTTime_IsReady() == 0U)
  {
    return;
  }

  elapsed_cycles = DWTTime_GetCycles() - start_cycles;
  elapsed_us = elapsed_cycles / (SystemCoreClock / 1000000U);
  if (elapsed_us > 65535U)
  {
    elapsed_us = 65535U;
  }

  s_pid_loop_time_us = (uint16_t)elapsed_us;
}

/*
 * 功能：按 50 Hz 生成调试快照并按值投递到 dataToLCDQueue
 * 输入：无
 * 输出：无（队列项为 80 字节完整 LCD_Data_t）
 */
static void PIDTask_UpdateDisplayQueue(void)
{
  LCD_Data_t *snapshot;
  uint32_t now_ms;
  uint32_t imu_age_ms;
  float target_speed;
  float target_pitch;
  float target_yaw;
  float current_yaw;
  uint8_t flags;

  /*
   * 250 Hz 基础循环累加 50，每满 250 发送一次：
   * 每 5 个 PID tick 发送一次，稳定 50 Hz。
   */
  s_display_div_accum += PID_DISPLAY_UPDATE_HZ;
  if (s_display_div_accum < PID_INNER_LOOP_HZ)
  {
    return;
  }
  s_display_div_accum -= PID_INNER_LOOP_HZ;

  if (dataToLCDQueueHandle == NULL)
  {
    return;
  }

  /* CubeMX 队列元素必须是 80 字节，否则 osMessageQueueGet 会写越界 */
  if (osMessageQueueGetMsgSize(dataToLCDQueueHandle) !=
      (uint32_t)sizeof(LCD_Data_t))
  {
    return;
  }

  snapshot = &s_lcd_snapshot;
  snapshot->sequence = ++s_lcd_sequence;

  switch (s_pid_state)
  {
    case PID_STATE_POSITION:
      target_speed = s_outer_target_speed;
      target_pitch = s_middle_target_pitch;
      target_yaw = s_pid_input.target_yaw_angle;
      current_yaw = PIDTask_GetYawRelative();
      break;

    case PID_STATE_SPEED:
      target_speed = s_pid_input.target_speed;
      target_pitch = s_middle_target_pitch;
      target_yaw = 0.0f;
      current_yaw = s_pid_input.current_yaw_angle;
      break;

    case PID_STATE_ATTITUDE:
      target_speed = 0.0f;
      target_pitch = s_middle_target_pitch;
      target_yaw = 0.0f;
      current_yaw = s_pid_input.current_yaw_angle;
      break;

    case PID_STATE_STOP:
    default:
      target_speed = 0.0f;
      target_pitch = 0.0f;
      target_yaw = 0.0f;
      current_yaw = s_pid_input.current_yaw_angle;
      break;
  }

  now_ms = HAL_GetTick();

  if ((s_imu_data_valid != 0U) && (now_ms >= s_imu_last_timestamp_ms))
  {
    imu_age_ms = now_ms - s_imu_last_timestamp_ms;
  }
  else
  {
    imu_age_ms = 0xFFFFFFFFU;
  }

  flags = 0U;
  if (IMU_IsReady() != 0U)
  {
    flags |= LCD_FLAG_IMU_READY;
  }
  if (s_imu_data_valid != 0U)
  {
    flags |= LCD_FLAG_IMU_VALID;
  }
  if ((imu_age_ms == 0xFFFFFFFFU) || (imu_age_ms > LCD_IMU_STALE_MS))
  {
    flags |= LCD_FLAG_IMU_STALE;
  }
  if (s_display_queue_drop_count != 0U)
  {
    flags |= LCD_FLAG_QUEUE_DROP;
  }

  snapshot->timestamp_ms = now_ms;
  snapshot->imu_timestamp_ms =
      (s_imu_data_valid != 0U) ? s_imu_last_timestamp_ms : 0U;
  snapshot->imu_age_ms = imu_age_ms;
  snapshot->imu_error_count = IMU_GetErrorCount();
  snapshot->queue_drop_count = s_display_queue_drop_count;
  snapshot->param_status = s_param_status;
  snapshot->param_version = s_param_version;
  snapshot->param_seq = s_param_seq;
  snapshot->param_id = s_param_id;

  snapshot->target_distance =
      PIDTask_RoundToInt32(s_pid_input.target_distance * 1000.0f);
  snapshot->current_distance = PIDTask_RoundToInt32(
      (s_pid_input.current_position - s_position_params.position_start_m) *
      1000.0f);
  snapshot->target_speed = PIDTask_RoundToInt32(target_speed * 1000.0f);
  snapshot->current_speed =
      PIDTask_RoundToInt32(s_pid_input.current_speed * 1000.0f);
  snapshot->encoder_left = Encoder_GetLeftTotal();
  snapshot->encoder_right = Encoder_GetRightTotal();

  snapshot->target_pitch_0p1deg = PIDTask_ToInt16(target_pitch * 10.0f);
  snapshot->current_pitch_0p1deg =
      PIDTask_ToInt16(s_pid_input.current_pitch * 10.0f);
  snapshot->target_yaw_0p1deg = PIDTask_ToInt16(target_yaw * 10.0f);
  snapshot->current_yaw_0p1deg = PIDTask_ToInt16(current_yaw * 10.0f);
  snapshot->target_yaw_rate_0p1dps =
      PIDTask_ToInt16(s_middle_target_yaw_rate * 10.0f);
  snapshot->current_yaw_rate_0p1dps =
      PIDTask_ToInt16(s_pid_input.current_yaw_rate * 10.0f);
  snapshot->current_pitch_rate_0p1dps =
      PIDTask_ToInt16(s_pid_input.current_pitch_rate * 10.0f);
  snapshot->output_left = s_pid_output_left;
  snapshot->output_right = s_pid_output_right;
  snapshot->mpu_pitch_rate_0p1dps =
      PIDTask_ToInt16(MPU6050_GetPitchRateDps() * 10.0f);
  snapshot->mpu_status = (int16_t)(((MPU6050_IsReady() != 0U) ? 0x01 : 0x00) |
                                   ((FastAtt_IsAlive() != 0U)    ? 0x02 : 0x00));

  snapshot->loop_time_us = s_pid_loop_time_us;
  snapshot->mode = (uint8_t)s_pid_state;
  snapshot->flags = flags;
  if (MPU6050_IsReady() != 0U)
  {
    snapshot->flags = (uint8_t)(snapshot->flags | LCD_FLAG_MPU_READY);
  }
  snapshot->imu_ready = IMU_IsReady();
  snapshot->imu_valid = s_imu_data_valid;

  /* 覆盖语义：只保留最新快照；队列满时先丢掉旧项再写入 */
  if (osMessageQueueGetCount(dataToLCDQueueHandle) != 0U)
  {
    LCD_Data_t discard;
    (void)osMessageQueueGet(dataToLCDQueueHandle, &discard, NULL, 0U);
  }

  if (osMessageQueuePut(dataToLCDQueueHandle, &s_lcd_snapshot, 0U, 0U) != osOK)
  {
    s_display_queue_drop_count++;
  }
}


/*
 * 功能：把数值限制在 [-limit, +limit] 内
 * 输入：value —— 待限幅数值；limit —— 正限幅值
 * 输出：限幅后的数值
 */
float PID_Clamp(float value, float limit)
{
  if (value > limit)
  {
    return limit;
  }

  if (value < -limit)
  {
    return -limit;
  }

  return value;
}

/*
 * 功能：位置外环（共模位置 PD -> 目标直行速度）
 * 输入：params —— 位置控制器参数；
 *       target_distance —— 目标共模位移（m）；
 *       dt —— 控制周期（s）
 * 输出：target_speed —— 目标速度（m/s）
 *
 * 说明：current_distance = position_current_m - position_start_m；
 *       只使用编码器共模位置，不再使用差模量。
 */
void PositionController_Update(const PositionControllerParams_t *params,
                               float target_distance,
                               float dt,
                               float *target_speed)
{
  float current_distance = params->position_current_m - params->position_start_m;
  float e_distance = target_distance - current_distance;
  float d_distance = 0.0f;

  if (dt > 0.0f)
  {
    d_distance = (e_distance - s_position_last_distance_error) / dt;
  }

  *target_speed = params->kp_distance * e_distance
                  + params->kd_distance * d_distance;
  *target_speed = PID_Clamp(*target_speed, params->max_speed);

  s_position_last_distance_error = e_distance;
}

/*
 * 功能：进入位置模式时锁存共模起点（m），并清零微分历史
 * 输入：无（使用 s_position_params.position_current_m）
 * 输出：无
 */
void PositionController_Start(void)
{
  s_position_params.position_start_m = s_position_params.position_current_m;
  s_position_last_distance_error = 0.0f;
}

/*
 * 功能：只清位置环微分历史，不动位置起点
 * 输入：无
 * 输出：无
 */
void PositionController_ResetDerivative(void)
{
  s_position_last_distance_error = 0.0f;
}

/*
 * 功能：中环共模速度控制器（速度 PI(D) -> 目标倾角）
 * 输入：params —— 速度控制器参数；
 *       target_speed / current_speed —— 目标/当前共模速度（m/s）；
 *       dt —— 控制周期（s）
 * 输出：target_pitch —— 目标倾角（deg）
 *
 * 说明：只处理共模/直行速度；yaw 角度由 YawAngleController_Update() 单独处理。
 *
 * 积分（ki_speed > 0 时启用）：
 *   - 作用：消除坡/风等恒定扰动下的站位偏移（纯 P 没有平衡点，会一直漂）；
 *   - 抗饱和：限的是"积分项贡献 ki*I"（单位 deg），不是 I 本身；
 *     上限 = max_pitch，并在输出饱和且误差同向时冻结积分；
 *   - ki_speed = 0 时清零积分，退化为纯 P(D)。
 * 按 datasheet/调参指南.pdf：速度环默认不加 D（编码器量化噪声会被放大）。
 */
void SpeedController_Update(const SpeedControllerParams_t *params,
                            float target_speed, float current_speed,
                            float dt,
                            float *target_pitch)
{
  float e_speed = target_speed - current_speed;
  float d_speed = 0.0f;
  float p_term;
  float out;

  if (dt > 0.0f)
  {
    d_speed = (e_speed - s_speed_last_speed_error) / dt;
  }

  p_term = params->kp_speed * e_speed + params->kd_speed * d_speed;
  out    = p_term;

  if (params->ki_speed > 0.0f)
  {
    float i_term   = params->ki_speed * s_speed_integral;
    float unsat    = p_term + i_term;
    uint8_t freeze = 0U;

    /* 条件积分：输出已到限幅且误差还想往同方向推 -> 不再累积 */
    if ((unsat >= params->max_pitch) && (e_speed > 0.0f))
    {
      freeze = 1U;
    }
    else if ((unsat <= -params->max_pitch) && (e_speed < 0.0f))
    {
      freeze = 1U;
    }

    if ((freeze == 0U) && (dt > 0.0f))
    {
      s_speed_integral += e_speed * dt;
    }

    /* 按积分项贡献限幅（deg），再把状态反算回去，避免状态与输出不一致 */
    i_term = params->ki_speed * s_speed_integral;
    i_term = PID_Clamp(i_term, params->max_pitch);
    s_speed_integral = i_term / params->ki_speed;

    out = p_term + i_term;
  }
  else
  {
    s_speed_integral = 0.0f;
  }

  *target_pitch = PID_Clamp(out, params->max_pitch);

  s_speed_last_speed_error = e_speed;
}

/*
 * 功能：速度控制器复位（清零微分历史与积分）
 * 输入：无
 * 输出：无
 */
void SpeedController_Reset(void)
{
  s_speed_last_speed_error = 0.0f;
  s_speed_integral = 0.0f;
}

/*
 * 功能：把角度归一化到 [-180, 180)
 * 输入：angle —— 任意角度，deg
 * 输出：归一化后的角度，deg
 */
static float PIDTask_Wrap180(float angle)
{
  float wrapped = fmodf(angle + 180.0f, 360.0f);

  if (wrapped < 0.0f)
  {
    wrapped += 360.0f;
  }

  return wrapped - 180.0f;
}

/*
 * 功能：锁存 yaw 相对角零点（进入位置/速度模式时调用）
 * 输入：无
 * 输出：无
 */
static void PIDTask_ResetYawReference(void)
{
  s_yaw_zero_deg = s_pid_input.current_yaw_angle;
  s_pid_input.target_yaw_angle = 0.0f;
  YawAngleController_Reset();
}

/*
 * 功能：返回相对零点的当前 yaw 角
 * 输入：无
 * 输出：yaw 相对角，deg，范围 [-180, 180)
 */
static float PIDTask_GetYawRelative(void)
{
  return PIDTask_Wrap180(s_pid_input.current_yaw_angle - s_yaw_zero_deg);
}

/*
 * 功能：yaw 角度环（角度 PD -> 目标 yaw rate，并限幅）
 * 输入：params —— yaw 角度控制器参数；
 *       target_yaw_angle / current_yaw_angle —— 目标/当前 yaw 角（deg）；
 *       dt —— 控制周期（s）
 * 输出：target_yaw_rate —— 目标 yaw rate（deg/s）
 */
void YawAngleController_Update(const YawAngleControllerParams_t *params,
                               float target_yaw_angle,
                               float current_yaw_angle,
                               float dt,
                               float *target_yaw_rate)
{
  float e_yaw = PIDTask_Wrap180(target_yaw_angle - current_yaw_angle);
  float d_yaw = 0.0f;

  if (dt > 0.0f)
  {
    d_yaw = (e_yaw - s_yaw_angle_last_error) / dt;
  }

  *target_yaw_rate = params->kp_angle * e_yaw
                     + params->kd_angle * d_yaw;
  *target_yaw_rate = PID_Clamp(*target_yaw_rate, params->max_rate_dps);

  s_yaw_angle_last_error = e_yaw;
}

/*
 * 功能：yaw 角度控制器复位（清零微分历史）
 * 输入：无
 * 输出：无
 */
void YawAngleController_Reset(void)
{
  s_yaw_angle_last_error = 0.0f;
}

/*
 * 功能：姿态/yaw rate 内环计算（倾角 PD -> 共模 PWM；yaw rate PI -> 差模 PWM）
 * 输入：params —— 姿态控制器参数；
 *       target_pitch / current_pitch —— 目标/当前倾角（deg）；
 *       pitch_rate —— 当前俯仰角速度（deg/s）；
 *       target_yaw_rate / current_yaw_rate —— 目标/当前 yaw 角速度（deg/s）；
 *       dt —— 控制周期（s）
 * 输出：pwm_left / pwm_right —— 左右电机 PWM
 *
 * 说明（yaw rate PI 的抗饱和）：
 *   - 积分状态 s_yaw_rate_integral 的单位是 deg（角速度误差 × 时间）；
 *   - 输出真正需要限幅的是积分项贡献 ki * I（PWM），不是 I 本身；
 *   - 积分项贡献上限 = min(PID_YAW_INTEGRAL_AUTHORITY * max_diff_pwm,
 *                         max_yaw_integral)；
 *   - 条件积分：差模已经饱和、且误差仍要求同向增大时冻结积分；
 *   - ki_yaw_rate <= 0 时清零积分，避免除零和残留状态。
 */
void AttitudeController_Update(const AttitudeControllerParams_t *params,
                                      float target_pitch, float current_pitch,
                                      float pitch_rate,
                                      float target_yaw_rate, float current_yaw_rate,
                                      float current_speed,
                                      float dt,
                                      float *pwm_left, float *pwm_right)
{
  float e_pitch = current_pitch - target_pitch;
  float e_yaw_rate = target_yaw_rate - current_yaw_rate;
  float pwm_common;
  float pwm_diff;
  float pwm_diff_unsat;
  float integral_term;
  float integral_limit_pwm;
  float integral_limit;
  uint8_t integrate = 1U;

  /*
   * 共模：倾角 PD + 速度前馈。
   * 前馈项抵消电机反电动势（没有它，带速度时纯 PD 闭环会发散），
   * 系数 PID_ATT_FF_SPEED 由 matlab/balance_model.m 的 k_ff 得出。
   */
  pwm_common = params->kp_pitch * e_pitch
             + params->kd_pitch * pitch_rate
             + params->ff_speed * current_speed;
  pwm_common = PID_Clamp(pwm_common, params->max_pwm);

  if (params->ki_yaw_rate > 0.0f)
  {
    /* 先用当前积分状态算出未限幅输出，用于判断是否已饱和 */
    integral_term = params->ki_yaw_rate * s_yaw_rate_integral;
    pwm_diff_unsat = params->kp_yaw_rate * e_yaw_rate + integral_term;

    if ((pwm_diff_unsat >= params->max_diff_pwm) && (e_yaw_rate > 0.0f))
    {
      integrate = 0U; /* 正向饱和，误差仍要求加大 -> 冻结积分 */
    }
    else if ((pwm_diff_unsat <= -params->max_diff_pwm) && (e_yaw_rate < 0.0f))
    {
      integrate = 0U; /* 反向饱和，误差仍要求加大 -> 冻结积分 */
    }

    if ((dt > 0.0f) && (integrate != 0U))
    {
      s_yaw_rate_integral += e_yaw_rate * dt;
    }

    /* 积分项对差模 PWM 的贡献上限，再折算回积分状态（deg） */
    integral_limit_pwm = PID_YAW_INTEGRAL_AUTHORITY * params->max_diff_pwm;
    if (integral_limit_pwm > params->max_yaw_integral)
    {
      integral_limit_pwm = params->max_yaw_integral;
    }

    integral_limit = integral_limit_pwm / params->ki_yaw_rate;
    s_yaw_rate_integral = PID_Clamp(s_yaw_rate_integral, integral_limit);
  }
  else
  {
    s_yaw_rate_integral = 0.0f;
  }

  pwm_diff = params->kp_yaw_rate * e_yaw_rate
             + params->ki_yaw_rate * s_yaw_rate_integral;
  pwm_diff = PID_Clamp(pwm_diff, params->max_diff_pwm);

  *pwm_left = PID_Clamp(pwm_common - pwm_diff, params->max_pwm);
  *pwm_right = PID_Clamp(pwm_common + pwm_diff, params->max_pwm);
}

/*
 * 功能：姿态/yaw rate 内环复位（清零积分）
 * 输入：无
 * 输出：无
 */
void AttitudeController_Reset(void)
{
  s_yaw_rate_integral = 0.0f;
}

/*
 * 功能：设置单侧电机 PWM 方向与比较值
 * 输入：left_wheel —— 1 = 左轮，0 = 右轮；
 *       forward —— 1 = 正转，0 = 反转；
 *       compare —— PID 输出比较值，0 ~ PID_ATT_MAX_PWM（1000）
 * 输出：无
 *
 * 电机驱动逻辑：
 *   AIN1=1, AIN2=0, PWM -> 正转
 *   AIN1=0, AIN2=1, PWM -> 反转
 *   AIN1=0, AIN2=0       -> 短路刹车（compare=0 时使用）
 *   AIN1=1, AIN2=1       -> 自由停车（当前未使用）
 *
 * 引脚：
 *   左轮：LF=PD11 -> AIN1，LB=PD10 -> AIN2，LPWM=PA2/TIM2_CH3
 *   右轮：RF=PA4  -> AIN1，RB=PA5  -> AIN2，RPWM=PA1/TIM2_CH2
 */
void SETPWM(uint8_t left_wheel, uint8_t forward, uint16_t compare)
{
  static uint8_t s_pwm_started = 0U;

  GPIO_TypeDef *ain1_port;
  GPIO_TypeDef *ain2_port;
  uint16_t ain1_pin;
  uint16_t ain2_pin;
  uint32_t channel;
  uint32_t arr;
  uint32_t compare_max;
  uint32_t ccr;

  if (left_wheel != 0U)
  {
    ain1_port = LF_GPIO_Port;
    ain1_pin = LF_Pin;
    ain2_port = LB_GPIO_Port;
    ain2_pin = LB_Pin;
    channel = TIM_CHANNEL_3;
  }
  else
  {
    ain1_port = RF_GPIO_Port;
    ain1_pin = RF_Pin;
    ain2_port = RB_GPIO_Port;
    ain2_pin = RB_Pin;
    channel = TIM_CHANNEL_2;
  }

  /*
   * TIM2 的 ARR 必须是合理的 PWM 周期。当前配置为 Prescaler=0、Period=4199
   *（20 kHz）；如果 CubeMX 重新生成后把 Period 改回 4294967295，
   * PWM 频率约 0.02 Hz，这里会禁止启动并保持刹车。
   */
  arr = __HAL_TIM_GET_AUTORELOAD(&htim2);
  if ((arr == 0U) || (arr > 100000U))
  {
    HAL_GPIO_WritePin(ain1_port, ain1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ain2_port, ain2_pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim2, channel, 0U);
    return;
  }

  if (s_pwm_started == 0U)
  {
    if ((HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3) != HAL_OK) ||
        (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) != HAL_OK))
    {
      HAL_GPIO_WritePin(ain1_port, ain1_pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(ain2_port, ain2_pin, GPIO_PIN_RESET);
      return;
    }
    s_pwm_started = 1U;
  }

  /* compare=0：AIN1=AIN2=0，短路刹车 */
  if (compare == 0U)
  {
    HAL_GPIO_WritePin(ain1_port, ain1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ain2_port, ain2_pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim2, channel, 0U);
    return;
  }

  if (forward != 0U)
  {
    HAL_GPIO_WritePin(ain1_port, ain1_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(ain2_port, ain2_pin, GPIO_PIN_RESET);
  }
  else
  {
    HAL_GPIO_WritePin(ain1_port, ain1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ain2_port, ain2_pin, GPIO_PIN_SET);
  }

  compare_max = (uint32_t)PID_ATT_MAX_PWM;
  if (compare > compare_max)
  {
    compare = (uint16_t)compare_max;
  }

  ccr = ((uint32_t)compare * arr) / compare_max;
  if (ccr > arr)
  {
    ccr = arr;
  }

  __HAL_TIM_SET_COMPARE(&htim2, channel, ccr);
}

/************************ (C) COPYRIGHT *****END OF FILE***********************/

