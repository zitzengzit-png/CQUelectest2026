/**
  ******************************************************************************
  * @file    control_task.c
  * @brief   主控任务：调参/原地停止/路径/巡线对齐状态机与 Controlqueue 命令发布。
  ******************************************************************************
  * @note    状态机 1：无线调参 DEBUG（CONTROL_STATE_DEBUG）：
  *            KEY0（PE4）由 GPIO 轮询进入/退出；
  *            进入后只发一次 ATTITUDE(0,0)，之后等待 USART6 64 B 调参帧；
  *            帧校验通过后把参数覆盖写入 paramQueueToPid，并把帧内目标
  *            通过 Controlqueue 发给 PID；无新帧不重复发姿态命令。
  *
  *          状态机 2：原地停止模式（CONTROL_STATE_HOLD）：
  *            进入时只发布一次 POSITION 命令，value1=0（不前进），
  *            value2=0（不转向），保持当前位置和航向。
  *
  *          状态机 3：路径测试模式（CONTROL_STATE_RUN）：
  *            进入时发布一次 POSITION(1100 mm, 0)，向前行驶 110 cm；
  *            行驶期间每 20 ms 轮询 F1~F8 并保存原始电平和掩码；
  *            任意一路检测到黑线 -> 立即发布 POSITION(0, 0) 原地停车，
  *            并用 FreeRTOS 单次软件定时器让蜂鸣器响 1 s；
  *            响期间频率从 2500 Hz 开始，每个 controlTask 周期减 50 Hz
  *            （PSC=51，保持 50% 占空比），形成频率扫描。
  *
  *          状态机 4：巡线对齐模式（CONTROL_STATE_SM4）：
  *            直行 110 cm -> 首次压线巡线 -> 前轮丢线后退 5 cm ->
  *            前后加权中心对齐 -> 再直行 110 cm -> 再次巡线 ->
  *            第二次前轮丢线停车（POSITION 0/0）。
  *            每次前轮黑线出现/消失都触发 1 s 蜂鸣器频率扫描。
  *            巡线用前后加权中心的共模/差模偏差做转向 P 和速度反比例 P；
  *            对齐用前后中心差做 P，连续 10 帧在容差内认为对齐。
  *            巡线末段：每次开始巡线记录编码器共模起点，行进 30π cm 后
  *            最大前进速度线性降到 40π cm 的 50%。
  *
  *          状态机 5：四次 zigzag + 巡线（CONTROL_STATE_SM5）：
  *            进入后原地保持 1 s -> 启动对齐一次 ->
  *            右转 atan(1.25)≈51.34° -> 直行 130 cm（编码器到点误差 <3 cm）；
  *            直行中遇线立即巡线；到点未遇线则左转同角度，SPEED 模式找线；
  *            巡线到前轮丢线 -> 后退 5 cm -> 左转同角度 -> 直行 130 cm；
  *            途中遇线巡线，到点未遇线则右转同角度，SPEED 模式找线；
  *            第二次巡线丢线后计一个周期，连续执行 4 个周期，最后 POSITION(0,0)。
  *            转角完成用 IMU yaw 判断（连续 3 帧 ±2°），转向目标通过 POSITION value2 下发；
  *            每段 130 cm 的起点/终点编码器值在命令入队成功后记录并逐周期比较。
  *            每次巡线也记录共模起点，末段 30π→40π cm 把最大速度降到 50%。
  *
  *          全局 currentstatemachine 选择状态机：
  *            0 IDLE / 1 DEBUG / 2 原地停止 / 3 路径测试 /
  *            4 巡线对齐 / 5 四次zigzag / 6 STOP
  *            （0 IDLE、6 STOP 暂未实现）
  *          KEY_UP（PA0）只循环 2 -> 3 -> 4 -> 5 -> 2；
  *          DEBUG 只由 KEY0 进入/退出。上电默认 2（原地停止）。
  *
  *          状态机 5 已实现当前 zigzag 流程；后续可继续接入完整 A/B/C/D 路径、到点提示和计时。
  ******************************************************************************
  */

/* 头文件包含 ----------------------------------------------------------------*/
#include <math.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "cmsis_os.h"
#include "control_task.h"
#include "pid_task.h"
#include "imu_task.h"
#include "encoder.h"
#include "mpu6050.h"
#include "line_sensor.h"
#include "tune_link.h"

/* 状态机 3：路径测试参数 */
#define CONTROL_RUN_FORWARD_MM           1100  /* 位置模式向前 110 cm */
#define CONTROL_RUN_BUZZER_MS            1000U /* 蜂鸣器响 1 s */

/* 蜂鸣器频率扫描：开始响后每个 controlTask 周期（20 ms）频率减 50 Hz */
#define CONTROL_BUZZER_START_FREQ_HZ     2500U /* 起始频率 2500 Hz */
#define CONTROL_BUZZER_FREQ_STEP_HZ      50U   /* 每个 20 ms 周期减小 50 Hz */
#define CONTROL_BUZZER_MIN_FREQ_HZ       50U   /* 最低频率 50 Hz */

/*
 * TIM11 时钟 = APB2 定时器时钟 168 MHz。16 位 ARR 在 PSC=0 时最低只能到
 * 2563 Hz，因此这里把 PSC 设为 51：
 *   TIM11 计数时钟 = 168 MHz / (51 + 1) = 3.230769 MHz
 *   2500 Hz -> ARR = 1291
 *     50 Hz -> ARR = 64614（仍在 16 位范围内）
 * 这样 2500 -> 50 Hz 的整个扫描范围都能用 16 位 ARR 表示。
 */
#define CONTROL_BUZZER_TIM_PRESCALER     51U
#define CONTROL_BUZZER_TIMER_CLOCK_HZ    \
  (168000000UL / (CONTROL_BUZZER_TIM_PRESCALER + 1U))

/* ========================================================================== */
/* 状态机 4：直行 + 巡线 + 后退对齐                                          */
/* ========================================================================== */

#define CONTROL_SM4_FORWARD_MM            1100   /* 每段直行 110 cm */
#define CONTROL_SM4_REVERSE_MM            (-50)  /* 前轮丢线后后退 5 cm */
#define CONTROL_SM4_REVERSE_WAIT_MS       600U   /* 后退命令等待时间，按实车调 */

/*
 * 8 路光电加权中心：下标 0..7 对应 x1..x8，按传感器排中心为 0 计算位置。
 * 如果某一排传感器安装方向相反，把对应 POS_SIGN 改为 -1。
 */
#define CONTROL_LF_FRONT_POS_SIGN         (+1.0f)
#define CONTROL_LF_REAR_POS_SIGN          (+1.0f)
#define CONTROL_LF_STEER_SIGN             (-1.0f) /* 实车转向反了改 +1 */
#define CONTROL_LF_COMMON_TARGET_MM       0.0f
#define CONTROL_LF_DIFF_TARGET_MM         0.0f
#define CONTROL_LF_STEER_DIFF_WEIGHT      1.0f
#define CONTROL_LF_SPEED_DIFF_WEIGHT      1.0f

/*
 * 巡线 P 控制：
 *   转向角速度 ∝ 综合偏差；
 *   前进速度 = 基础速度 - K * 综合偏差（反比例），并限幅。
 * 参数是初始值，实车再整定。
 */
#define CONTROL_LF_BASE_SPEED_MM_S        400.0f
#define CONTROL_LF_MIN_SPEED_MM_S         80.0f
#define CONTROL_LF_MAX_SPEED_MM_S         400.0f
#define CONTROL_LF_SPEED_KP               8.0f   /* mm/s per mm */
#define CONTROL_LF_YAW_KP                 6.0f   /* deg/s per mm */
#define CONTROL_LF_MAX_RATE_DPS           45.0f  /* 巡线 yaw rate 上限 ±45°/s */

/*
 * 巡线末段降速：每次开始巡线记录共模编码器起点；
 * 行进到 30π cm 后开始线性降低最大前进速度，到 40π cm 时降为 50%。
 * 30π cm = 0.9425 m，40π cm = 1.2566 m。
 */
#define CONTROL_LF_SLOWDOWN_START_M       (30.0f * 3.14159265f / 100.0f)
#define CONTROL_LF_SLOWDOWN_END_M         (40.0f * 3.14159265f / 100.0f)
#define CONTROL_LF_SLOWDOWN_MIN_SCALE     0.5f

/*
 * 对齐 P 控制：前后加权中心差 - alinetarget -> 目标 yaw rate。
 * alinetarget 是全局 volatile 变量，可在调试器里直接修改。
 */
#define CONTROL_ALIGN_KP                  8.0f   /* deg/s per mm */
#define CONTROL_ALIGN_MAX_RATE_DPS        60.0f
#define CONTROL_ALIGN_STEER_SIGN          (-1.0f)
#define CONTROL_ALIGN_TOLERANCE_MM        2.0f
#define CONTROL_ALIGN_SETTLE_FRAMES       10U

/* ========================================================================== */
/* 状态机 5：四次 zigzag + 巡线                                               */
/* ========================================================================== */

#define CONTROL_SM5_START_WAIT_MS          1000U
#define CONTROL_SM5_TURN_0P1DEG            513      /* atan(1.25)=51.340°，0.1° 单位 */
#define CONTROL_SM5_STRAIGHT_MM            1300
#define CONTROL_SM5_REVERSE_MM             (-50)
#define CONTROL_SM5_ENDPOINT_TOLERANCE_M   0.03f    /* 130 cm 到点：3 cm */
#define CONTROL_SM5_REVERSE_TOLERANCE_M    0.01f    /* 后退 5 cm：1 cm */
#define CONTROL_SM5_SEARCH_SPEED_MM_S      250
#define CONTROL_SM5_TURN_TOLERANCE_DEG     2.0f
#define CONTROL_SM5_TURN_SETTLE_FRAMES     3U
#define CONTROL_SM5_CYCLE_COUNT            4U

/* KEY0 / KEY_UP 上升沿中断消抖：200 ms 内的重复边沿忽略 */
#define CONTROL_KEY_DEBOUNCE_MS          200U

/* 私有类型定义 --------------------------------------------------------------*/
typedef enum
{
  CONTROL_STATE_IDLE = 0,  /* 空闲：等待启动条件 */
  CONTROL_STATE_DEBUG,     /* 状态机 1：无线调参 DEBUG */
  CONTROL_STATE_HOLD,      /* 状态机 2：原地停止，POSITION 0/0 只发一次 */
  CONTROL_STATE_RUN,       /* 状态机 3：前进 110cm + F1~F8 黑线停车 + 蜂鸣器 1s */
  CONTROL_STATE_SM4,       /* 状态机 4：直行 + 巡线 + 后退 5cm + 对齐 */
  CONTROL_STATE_SM5,       /* 状态机 5：四次 zigzag + 巡线 */
  CONTROL_STATE_STOP       /* 停止：输出停车命令并等待复位 */
} Control_State_t;

/* 状态机 3 的内部阶段 --------------------------------------------------------*/
typedef enum
{
  CONTROL_RUN_STATE_IDLE = 0,   /* 尚未下发 110cm 前进命令 */
  CONTROL_RUN_STATE_DRIVING,    /* 已下发前进命令，正在检测 F1~F8 */
  CONTROL_RUN_STATE_STOPPED     /* 已下发原地停车命令，蜂鸣器计时中/已结束 */
} Control_RunState_t;

/* 状态机 4 的内部阶段 --------------------------------------------------------*/
typedef enum
{
  CONTROL_SM4_STRAIGHT_1 = 0,   /* 第一次直行 110 cm */
  CONTROL_SM4_FOLLOW_1,         /* 第一次巡线 */
  CONTROL_SM4_REVERSE,          /* 前轮丢线：后退 5 cm */
  CONTROL_SM4_ALIGN,            /* 前后光电中心对齐 */
  CONTROL_SM4_STRAIGHT_2,       /* 第二次直行 110 cm */
  CONTROL_SM4_FOLLOW_2,         /* 第二次巡线 */
  CONTROL_SM4_STOPPING,         /* 第二次丢线：POSITION(0,0) 停车 */
  CONTROL_SM4_DONE              /* 已完成 */
} Control_Sm4State_t;

/* 状态机 5 的内部阶段 --------------------------------------------------------*/
typedef enum
{
  CONTROL_SM5_WAIT_START = 0,   /* 进入后原地等待 1 s */
  CONTROL_SM5_ALIGN,            /* 启动对齐一次 */
  CONTROL_SM5_TURN_RIGHT,       /* 周期开始：右转 atan(1.25) */
  CONTROL_SM5_STRAIGHT_1,       /* 直行 130 cm */
  CONTROL_SM5_TURN_LEFT_SEARCH, /* 未遇线：左转 atan(1.25) */
  CONTROL_SM5_SEARCH_SPEED_1,   /* 速度控制直行找线 */
  CONTROL_SM5_FOLLOW_1,         /* 第一次巡线 */
  CONTROL_SM5_REVERSE,          /* 丢线：后退 5 cm */
  CONTROL_SM5_TURN_LEFT_2,      /* 后退后左转 atan(1.25) */
  CONTROL_SM5_STRAIGHT_2,       /* 第二段直行 130 cm */
  CONTROL_SM5_TURN_RIGHT_SEARCH,/* 未遇线：右转 atan(1.25) */
  CONTROL_SM5_SEARCH_SPEED_2,   /* 速度控制直行找线 */
  CONTROL_SM5_FOLLOW_2,         /* 第二次巡线 */
  CONTROL_SM5_STOPPING,         /* 四次周期完成：POSITION(0,0) */
  CONTROL_SM5_DONE              /* 已完成 */
} Control_Sm5State_t;

/* 私有变量 ------------------------------------------------------------------*/
/*
 * 当前状态机选择：
 *   0 IDLE / 1 DEBUG / 2 HOLD / 3 RUN / 4 SM4 / 5 SM5 / 6 STOP
 * KEY_UP 只在 2..5 循环；KEY0（PE4 轮询）切换 HOLD/STOP 与 DEBUG。
 */
volatile uint8_t currentstatemachine = CONTROL_STATE_HOLD;

/* CubeMX 生成的深度 1 覆盖队列；itemsize: paramQueue=68, paramtocontroltask=64 */
extern osMessageQueueId_t paramQueueHandle;
extern osMessageQueueId_t paramtocontroltaskHandle;

/* USART6 固定接收缓存 */
static uint8_t s_tune_rx_frame[TUNE_FRAME_SIZE];

/* DEBUG 状态：无消息时只发一次 ATTITUDE(0,0) */
static uint8_t s_debug_attitude_sent = 0U;

/* KEY0 轮询消抖 */
#define CONTROL_KEYSTATE_ACTIVE_LEVEL   0U
#define CONTROL_KEYSTATE_DEBOUNCE_MS    80U
static uint8_t s_keystate_stable = 0U;
static uint32_t s_keystate_last_tick = 0U;

/*
 * 对齐目标：前后加权中心差的目标值，单位 = 相邻光电间距个数。
 *   target_mm   = alinetarget * LINE_SENSOR_PITCH_MM
 *   align_error = (front_center - rear_center) - target_mm
 * 例如 1.0f 表示前中心比后中心大 1 个探头间距（约 11.5 mm）；
 * 0.5f 表示相邻两路探头中间。因为光电是离散的，优先用整数个间距。
 * 调试器里可以直接修改。
 */
volatile float alinetarget = 0.0f;

static uint32_t s_control_wake_tick = 0U;
static volatile uint32_t s_control_run_count = 0U;

/* 上一次执行的状态机；用于检测 currentstatemachine 变化并重置一次性发布标志 */
static uint8_t s_active_state = 0xFFU;

/* 原地停止命令是否已经发布成功 */
static uint8_t s_hold_applied = 0U;

/* 状态机 3 内部阶段、最近一次 F1~F8 掩码、触发黑线掩码和电平快照 */
static Control_RunState_t s_run_state = CONTROL_RUN_STATE_IDLE;
static uint8_t s_run_last_front_mask = 0U;
static uint8_t s_run_black_mask = 0U;
static uint8_t s_run_trigger_levels[LINE_SENSOR_COUNT];

/* 蜂鸣器 PWM（TIM11_CH1/PF7）与 FreeRTOS 单次软件定时器 */
static osTimerId_t s_buzzer_timer = NULL;
static volatile uint8_t s_buzzer_on = 0U;
static volatile uint32_t s_buzzer_frequency_hz = CONTROL_BUZZER_START_FREQ_HZ;

/* 状态机 4 内部状态 */
static Control_Sm4State_t s_sm4_state = CONTROL_SM4_STRAIGHT_1;
static uint8_t s_sm4_command_sent = 0U;
static uint8_t s_sm4_front_detected = 0U;
static uint8_t s_sm4_front_prev_detected = 0U;
static uint8_t s_sm4_front_seen = 0U;
static uint8_t s_sm4_align_good_frames = 0U;
static uint32_t s_sm4_phase_tick = 0U;
static float s_sm4_align_error_mm = 0.0f;

/* 状态机 5 内部状态 */
static Control_Sm5State_t s_sm5_state = CONTROL_SM5_WAIT_START;
static uint8_t s_sm5_command_sent = 0U;
static uint8_t s_sm5_front_detected = 0U;
static uint8_t s_sm5_front_prev_detected = 0U;
static uint8_t s_sm5_front_seen = 0U;
static uint8_t s_sm5_align_good_frames = 0U;
static uint8_t s_sm5_cycle_index = 0U;        /* 已完成周期 0..4 */
static uint8_t s_sm5_position_yaw_valid = 0U; /* PID 正处于 POSITION 且 yaw 零点有效 */
static uint8_t s_sm5_yaw_zero_known = 0U;
static uint8_t s_sm5_turn_good_frames = 0U;
static uint32_t s_sm5_phase_tick = 0U;
static float s_sm5_segment_start_m = 0.0f;
static float s_sm5_segment_target_m = 0.0f;
static float s_sm5_segment_tolerance_m = 0.0f;
static float s_sm5_yaw_zero_deg = 0.0f;
static float s_sm5_target_yaw_deg = 0.0f;
static int16_t s_sm5_heading_0p1deg = 0;

/* KEY_UP EXTI 消抖时间戳（ms） */
static volatile uint32_t s_keymode_last_tick = 0U;

/* START arming: 0 = mode selected but not started; 1 = started */
static volatile uint8_t  s_run_armed = 0U;
static volatile uint32_t s_keystart_last_tick = 0U;

/* Requirement-1 stand check: 3 s window, 15 cm allowance */
static uint8_t  s_stand_active = 0U;
static uint32_t s_stand_t0_ms = 0U;
static float    s_stand_x0_m = 0.0f;
static float    s_stand_max_dev_m = 0.0f;
static uint8_t  s_stand_result = 0U;    /* 0=none 1=pass 2=fail */
static float    s_stand_dev_cm = 0.0f;

#define CONTROL_STAND_WINDOW_MS   3000U
#define CONTROL_STAND_MAX_DEV_M   0.150f

/* 前/后 8 路传感器原始电平：0/1，下标 0..7 对应 x1..x8 */
static uint8_t s_front_sensor_levels[LINE_SENSOR_COUNT];
static uint8_t s_back_sensor_levels[LINE_SENSOR_COUNT];

/* 前/后巡线位掩码：1 表示检测到线，bit0 = x1，bit7 = x8 */
static uint8_t s_front_line_mask = 0U;
static uint8_t s_back_line_mask = 0U;

/* 巡线末段降速（状态机 4/5 共用） */
static uint8_t s_lf_start_valid = 0U;
static float s_lf_start_position_m = 0.0f;

/* 私有函数声明 --------------------------------------------------------------*/
static void ControlTask_Init(void);
static void ControlTask_Update(void);
static void ControlTask_UpdateKeyState(void);
static void ControlTask_UpdateStandCheck(void);
static void ControlTask_StateIdle(void);
static void ControlTask_StateDebug(void);
static void ControlTask_StateHold(void);
static void ControlTask_StateRun(void);
static void ControlTask_StateSm4(void);
static void ControlTask_StateSm5(void);
static void ControlTask_StateStop(void);
static void ControlTask_DelayUntil(void);

/* 状态机 4：巡线/对齐辅助 */
static void ControlTask_Sm4Reset(void);
static void ControlTask_Sm4EnterPhase(Control_Sm4State_t phase);
static void ControlTask_LineFollowStart(void);
static void ControlTask_LineFollow(void);
static void ControlTask_Sm4Align(void);
static uint8_t ControlTask_LineWeightedCenter(uint8_t mask,
                                              float position_sign,
                                              float *center_mm);
static int16_t ControlTask_ToInt16(float value);

/* 状态机 5：四次 zigzag + 巡线 */
static void ControlTask_Sm5Reset(void);
static void ControlTask_Sm5EnterPhase(Control_Sm5State_t phase);
static void ControlTask_Sm5StartTurn(Control_Sm5State_t phase,
                                     int16_t delta_0p1deg);
static void ControlTask_Sm5OnPositionCommandSent(void);
static void ControlTask_Sm5Align(void);
static void ControlTask_Sm5TurnTick(Control_Sm5State_t next_phase);
static uint8_t ControlTask_Sm5DistanceReached(void);
static void ControlTask_Sm5SearchTick(Control_Sm5State_t follow_phase);
static float ControlTask_GetCommonPositionM(void);
static float ControlTask_Wrap180(float angle);

/* Controlqueue 命令发布 */
static uint8_t ControlTask_PublishCommand(uint8_t queue_mode,
                                          int16_t value1,
                                          int16_t value2);
static uint8_t ControlTask_PublishHoldCommand(void);
static uint16_t TuneLink_Crc16(const uint8_t *data, uint16_t length);

/* 蜂鸣器 PWM 与 FreeRTOS 软件定时器 */
static void ControlTask_BuzzerStart(void);
static void ControlTask_BuzzerStop(void);
static void ControlTask_BuzzerCancel(void);
static void ControlTask_BuzzerBeepOneSecond(void);
static void ControlTask_BuzzerSetFrequency(uint32_t frequency_hz);
static void ControlTask_BuzzerTick(void);
static void ControlTask_BuzzerTimerCallback(void *argument);

/* ========================================================================== */
/*                              以下为函数实现                                */
/* ========================================================================== */

/*
 * 功能：主控任务入口，按固定周期运行状态机
 * 输入：argument —— 任务参数（未使用）
 * 输出：无
 */
void StartcontrolTask(void *argument)
{
  (void)argument;

  (void)TuneLink_Init();
  ControlTask_Init();

  for (;;)
  {
    uint8_t state;

    s_control_run_count++;
    ControlTask_Update();

    state = currentstatemachine;

    /* 切换状态机时先关闭蜂鸣器，并重置“只发布一次”标志 */
    if (state != s_active_state)
    {
      ControlTask_BuzzerCancel();

      if (s_active_state == CONTROL_STATE_DEBUG)
      {
        TuneLink_ClearQueues();
      }

      s_active_state = state;
      s_hold_applied = 0U;
      s_run_state = CONTROL_RUN_STATE_IDLE;
      s_run_last_front_mask = 0U;
      s_run_black_mask = 0U;

      if (state == CONTROL_STATE_DEBUG)
      {
        TuneLink_ClearQueues();
        s_debug_attitude_sent = 0U;
      }

      if (state == CONTROL_STATE_SM4)
      {
        ControlTask_Sm4Reset();
      }
      else if (state == CONTROL_STATE_SM5)
      {
        ControlTask_Sm5Reset();
      }
    }

    /* RUN / SM4 / SM5 only move after START is pressed */
    if ((s_run_armed == 0U) &&
        ((state == CONTROL_STATE_RUN) || (state == CONTROL_STATE_SM4) ||
         (state == CONTROL_STATE_SM5)))
    {
      ControlTask_StateHold();
      ControlTask_DelayUntil();
      continue;
    }
    switch (state)
    {
      case CONTROL_STATE_DEBUG:
        ControlTask_StateDebug();
        break;

      case CONTROL_STATE_HOLD:
        ControlTask_StateHold();
        break;

      case CONTROL_STATE_RUN:
        ControlTask_StateRun();
        break;

      case CONTROL_STATE_SM4:
        ControlTask_StateSm4();
        break;

      case CONTROL_STATE_SM5:
        ControlTask_StateSm5();
        break;

      case CONTROL_STATE_STOP:
        ControlTask_StateStop();
        break;

      case CONTROL_STATE_IDLE:
      default:
        ControlTask_StateIdle();
        break;
    }

    ControlTask_DelayUntil();
  }
}

/*
 * 功能：主控任务一次性初始化
 * 输入：无
 * 输出：无
 */
static void ControlTask_Init(void)
{
  uint32_t i;

  /* 调试结束：上电进入状态机 2——原地停止（POSITION 0/0，只发一次） */
  currentstatemachine = CONTROL_STATE_HOLD;
  s_active_state = 0xFFU;
  s_hold_applied = 0U;

  /* 状态机 3 复位 */
  s_run_state = CONTROL_RUN_STATE_IDLE;
  s_run_last_front_mask = 0U;
  s_run_black_mask = 0U;

  /* DEBUG 与 KEY0 轮询初始化 */
  s_debug_attitude_sent = 0U;
  s_keystate_stable = (HAL_GPIO_ReadPin(KEYSTATE_GPIO_Port, KEYSTATE_Pin) ==
                   CONTROL_KEYSTATE_ACTIVE_LEVEL) ? 1U : 0U;
  s_keystate_last_tick = HAL_GetTick();
  s_keymode_last_tick = HAL_GetTick();

  s_control_wake_tick = osKernelGetTickCount();

  for (i = 0U; i < LINE_SENSOR_COUNT; i++)
  {
    s_front_sensor_levels[i] = 0U;
    s_back_sensor_levels[i] = 0U;
    s_run_trigger_levels[i] = 0U;
  }

  s_front_line_mask = 0U;
  s_back_line_mask = 0U;

  /* 蜂鸣器 PWM（TIM11_CH1/PF7）先关闭 */
  s_buzzer_on = 0U;
  s_buzzer_frequency_hz = CONTROL_BUZZER_START_FREQ_HZ;

  /*
   * 2500 Hz 在 PSC=0 时超出 16 位 ARR 能表示的范围，先把 TIM11 分频
   * 设为 51；这样 2500~50 Hz 都能用 ARR 表示。
   */
  __HAL_TIM_SET_PRESCALER(&htim11, CONTROL_BUZZER_TIM_PRESCALER);

  /*
   * 运行中会不断改 ARR/CCR，必须打开预装载：
   * 新值在下一个更新事件生效，避免计数器大于新 ARR 时越界。
   */
  htim11.Instance->CR1 |= TIM_CR1_ARPE;
  htim11.Instance->CCMR1 |= TIM_CCMR1_OC1PE;

  /* 先写入起始频率，再用 UG 强制把 PSC/ARR/CCR 装载到活动寄存器 */
  ControlTask_BuzzerSetFrequency(CONTROL_BUZZER_START_FREQ_HZ);
  htim11.Instance->EGR = TIM_EGR_UG;
  __HAL_TIM_CLEAR_FLAG(&htim11, TIM_FLAG_UPDATE);

  /* 创建 1 s 单次软件定时器；失败时状态机 3 不会启动蜂鸣器 */
  s_buzzer_timer = osTimerNew(ControlTask_BuzzerTimerCallback,
                              osTimerOnce, NULL, NULL);

  /* 上电先建立一次有效采样，避免第一拍数组为全 0 */
  LineSensor_ReadLevels(s_front_sensor_levels, s_back_sensor_levels);
  s_front_line_mask = LineSensor_LevelsToMask(s_front_sensor_levels);
  s_back_line_mask = LineSensor_LevelsToMask(s_back_sensor_levels);
}

/*
 * 功能：主控任务的周期更新入口
 * 输入：无
 * 输出：无
 *
 * 每个 20 ms 周期刷新一次前/后 8 路传感器电平，供巡线状态机使用。
 */
static void ControlTask_Update(void)
{
  LineSensor_ReadLevels(s_front_sensor_levels, s_back_sensor_levels);

  s_front_line_mask = LineSensor_LevelsToMask(s_front_sensor_levels);
  s_back_line_mask = LineSensor_LevelsToMask(s_back_sensor_levels);

  /* 蜂鸣器响期间，每个 20 ms 周期把频率减小 50 Hz */
  ControlTask_BuzzerTick();

  /* KEY0 只在任务上下文轮询，避免 EXTI4 与 KEYSTATE 冲突 */
  ControlTask_UpdateKeyState();
  ControlTask_UpdateStandCheck();
}

/*
 * 功能：KEY0 轮询消抖——在 HOLD/STOP 与 DEBUG 之间切换
 * 输入：无
 * 输出：无
 */
static void ControlTask_UpdateKeyState(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t pressed = (HAL_GPIO_ReadPin(KEYSTATE_GPIO_Port, KEYSTATE_Pin) ==
                     CONTROL_KEYSTATE_ACTIVE_LEVEL) ? 1U : 0U;

  if (pressed == s_keystate_stable)
  {
    return;
  }

  if ((now - s_keystate_last_tick) < CONTROL_KEYSTATE_DEBOUNCE_MS)
  {
    return;
  }

  s_keystate_last_tick = now;
  s_keystate_stable = pressed;

  if (pressed == 0U)
  {
    return;
  }

  if (currentstatemachine == CONTROL_STATE_DEBUG)
  {
    currentstatemachine = CONTROL_STATE_HOLD;
  }
  else if ((currentstatemachine == CONTROL_STATE_HOLD) ||
           (currentstatemachine == CONTROL_STATE_STOP))
  {
    currentstatemachine = CONTROL_STATE_DEBUG;
  }
}

/* 无线调参链路实现 ----------------------------------------------------------*/
static uint16_t TuneLink_Crc16(const uint8_t *data, uint16_t length)
{
  uint16_t crc = 0xFFFFU;
  uint8_t bit;

  while (length > 0U)
  {
    crc ^= (uint16_t)(*data) << 8;
    data++;
    length--;

    for (bit = 0U; bit < 8U; bit++)
    {
      crc = ((crc & 0x8000U) != 0U)
                ? (uint16_t)((crc << 1) ^ 0x1021U)
                : (uint16_t)(crc << 1);
    }
  }

  return crc;
}

uint8_t TuneLink_Init(void)
{
  if ((paramQueueHandle == NULL) || (paramtocontroltaskHandle == NULL))
  {
    return 0U;
  }

  if (HAL_UART_Receive_DMA(&huart6,
                           s_tune_rx_frame,
                           (uint16_t)TUNE_FRAME_SIZE) != HAL_OK)
  {
    return 0U;
  }

  return 1U;
}

void TuneLink_OnUsart6RxComplete(void)
{
  BaseType_t woken = pdFALSE;

  if (paramtocontroltaskHandle != NULL)
  {
    (void)xQueueOverwriteFromISR((QueueHandle_t)paramtocontroltaskHandle,
                                 s_tune_rx_frame,
                                 &woken);
  }

  (void)HAL_UART_Receive_DMA(&huart6,
                             s_tune_rx_frame,
                             (uint16_t)TUNE_FRAME_SIZE);

  portYIELD_FROM_ISR(woken);
}

void TuneLink_OnUsart6Error(void)
{
  (void)HAL_UART_AbortReceive(&huart6);
  (void)HAL_UART_Receive_DMA(&huart6,
                             s_tune_rx_frame,
                             (uint16_t)TUNE_FRAME_SIZE);
}

uint8_t TuneLink_TryReadFrame(TuneFrame_t *frame)
{
  if ((frame == NULL) || (paramtocontroltaskHandle == NULL))
  {
    return 0U;
  }

  return (xQueueReceive((QueueHandle_t)paramtocontroltaskHandle,
                        frame,
                        0U) == pdTRUE) ? 1U : 0U;
}

uint8_t TuneLink_SendPidMessage(const TunePidMsg_t *message)
{
  if ((message == NULL) || (paramQueueHandle == NULL))
  {
    return 0U;
  }

  return (xQueueOverwrite((QueueHandle_t)paramQueueHandle,
                          message) == pdTRUE) ? 1U : 0U;
}

uint8_t TuneLink_ReceivePidMessage(TunePidMsg_t *message)
{
  if ((message == NULL) || (paramQueueHandle == NULL))
  {
    return 0U;
  }

  return (xQueueReceive((QueueHandle_t)paramQueueHandle,
                        message,
                        0U) == pdTRUE) ? 1U : 0U;
}

void TuneLink_ClearQueues(void)
{
  TuneFrame_t frame;
  TunePidMsg_t message;

  if (paramtocontroltaskHandle != NULL)
  {
    (void)xQueueReceive((QueueHandle_t)paramtocontroltaskHandle, &frame, 0U);
  }
  if (paramQueueHandle != NULL)
  {
    (void)xQueueReceive((QueueHandle_t)paramQueueHandle, &message, 0U);
  }
}

uint8_t TuneLink_ParamIsValid(uint8_t id, float value)
{
  float min_value;
  float max_value;

  if (isfinite(value) == 0)
  {
    return 0U;
  }

  switch (id)
  {
    case TUNE_PARAM_KP_DISTANCE:
      min_value = 0.0f; max_value = 100.0f; break;
    case TUNE_PARAM_KD_DISTANCE:
      min_value = 0.0f; max_value = 50.0f; break;
    case TUNE_PARAM_MAX_SPEED:
      min_value = 0.05f; max_value = 1.0f; break;
    case TUNE_PARAM_KP_SPEED:
      min_value = 0.0f; max_value = 500.0f; break;
    case TUNE_PARAM_KD_SPEED:
      min_value = 0.0f; max_value = 100.0f; break;
    case TUNE_PARAM_MAX_PITCH:
      min_value = 1.0f; max_value = 30.0f; break;
    case TUNE_PARAM_KP_ANGLE:
      min_value = 0.0f; max_value = 100.0f; break;
    case TUNE_PARAM_KD_ANGLE:
      min_value = 0.0f; max_value = 50.0f; break;
    case TUNE_PARAM_MAX_RATE:
      min_value = 10.0f; max_value = 180.0f; break;
    case TUNE_PARAM_KP_PITCH:
      min_value = 0.0f; max_value = 10000.0f; break;
    case TUNE_PARAM_KD_PITCH:
      min_value = 0.0f; max_value = 5000.0f; break;
    case TUNE_PARAM_KP_YAW_RATE:
      min_value = 0.0f; max_value = 10000.0f; break;
    case TUNE_PARAM_KI_YAW_RATE:
      min_value = 0.0f; max_value = 5000.0f; break;
    case TUNE_PARAM_MAX_PWM:
      min_value = 0.0f; max_value = 4199.0f; break;
    case TUNE_PARAM_MAX_DIFF_PWM:
      min_value = 0.0f; max_value = 4199.0f; break;
    case TUNE_PARAM_MAX_YAW_INTEGRAL:
      min_value = 0.0f; max_value = 4199.0f; break;
    default:
      return 0U;
  }

  return ((value >= min_value) && (value <= max_value)) ? 1U : 0U;
}

uint8_t TuneLink_ParseFrame(const TuneFrame_t *frame, TuneParsed_t *parsed)
{
  const uint8_t *data;
  uint16_t crc_calc;
  uint16_t crc_rx;
  uint8_t i;
  float value;
  int16_t target1;
  int16_t target2;

  if ((frame == NULL) || (parsed == NULL))
  {
    return 0U;
  }

  data = frame->bytes;
  (void)memset(parsed, 0, sizeof(*parsed));
  parsed->seq = (uint16_t)data[4] | ((uint16_t)data[5] << 8);

  if ((data[0] != 0xA5U) || (data[1] != 0x5AU))
  {
    parsed->status = TUNE_STATUS_BAD_SYNC;
    return 0U;
  }
  if (data[2] != TUNE_FRAME_VERSION)
  {
    parsed->status = TUNE_STATUS_BAD_VERSION;
    return 0U;
  }
  if (data[3] != TUNE_FRAME_TYPE_SET)
  {
    parsed->status = TUNE_STATUS_BAD_TYPE;
    return 0U;
  }

  crc_calc = TuneLink_Crc16(data, 62U);
  crc_rx = (uint16_t)data[62] | ((uint16_t)data[63] << 8);
  if (crc_calc != crc_rx)
  {
    parsed->status = TUNE_STATUS_BAD_CRC;
    return 0U;
  }

  parsed->control_mode = data[6];
  parsed->count = data[7];
  if (parsed->count > TUNE_MAX_PARAMS)
  {
    parsed->count = 0U;
    parsed->status = TUNE_STATUS_BAD_COUNT;
    return 0U;
  }

  if (parsed->control_mode != 0xFFU)
  {
    target1 = (int16_t)((uint16_t)data[8] | ((uint16_t)data[9] << 8));
    target2 = (int16_t)((uint16_t)data[10] | ((uint16_t)data[11] << 8));
    parsed->target1 = target1;
    parsed->target2 = target2;

    switch (parsed->control_mode)
    {
      case CONTROL_MODE_STOP:
        break;
      case CONTROL_MODE_POSITION:
        if ((target1 < -5000) || (target1 > 5000) ||
            (target2 < -1800) || (target2 > 1800))
        {
          parsed->status = TUNE_STATUS_BAD_TARGET;
          return 0U;
        }
        break;
      case CONTROL_MODE_SPEED:
        if ((target1 < -2000) || (target1 > 2000) ||
            (target2 < -180) || (target2 > 180))
        {
          parsed->status = TUNE_STATUS_BAD_TARGET;
          return 0U;
        }
        break;
      case CONTROL_MODE_ATTITUDE:
        if ((target1 < -300) || (target1 > 300) ||
            (target2 < -180) || (target2 > 180))
        {
          parsed->status = TUNE_STATUS_BAD_TARGET;
          return 0U;
        }
        break;
      default:
        parsed->status = TUNE_STATUS_BAD_MODE;
        return 0U;
    }
  }

  for (i = 0U; i < parsed->count; i++)
  {
    parsed->params[i].id = data[12U + (i * 5U)];
    (void)memcpy(&value, &data[13U + (i * 5U)], sizeof(value));
    if (TuneLink_ParamIsValid(parsed->params[i].id, value) == 0U)
    {
      parsed->status = (parsed->params[i].id == 0U)
                           ? TUNE_STATUS_BAD_PARAM_ID
                           : TUNE_STATUS_BAD_PARAM_RANGE;
      return 0U;
    }
    parsed->params[i].value = value;
  }

  parsed->status = TUNE_STATUS_OK;
  return 1U;
}

/*
 * 功能：空闲状态处理
 * 输入：无
 * 输出：无
 */
static void ControlTask_StateIdle(void)
{
}

/*
 * 功能：无线调参 DEBUG 状态机
 * 输入：无
 * 输出：无
 *
 * 进入 DEBUG 后先发一次 ATTITUDE(0,0)；之后只等待 PC 帧。
 * 没有新帧时不重复发送姿态命令，PID 保持上一次 Controlqueue 目标。
 * 收到帧后校验，成功则覆盖写 paramQueueToPid，并按帧内目标发一次
 * Controlqueue；失败只把 NACK 结果交给 PID 回传。
 */
static void ControlTask_StateDebug(void)
{
  TuneFrame_t frame;
  TuneParsed_t parsed;
  TunePidMsg_t message;
  uint8_t i;

  if (s_debug_attitude_sent == 0U)
  {
    if (ControlTask_PublishCommand((uint8_t)CONTROL_MODE_ATTITUDE, 0, 0) != 0U)
    {
      s_debug_attitude_sent = 1U;
    }
  }

  if (TuneLink_TryReadFrame(&frame) == 0U)
  {
    return;
  }

  (void)TuneLink_ParseFrame(&frame, &parsed);

  (void)memset(&message, 0, sizeof(message));
  message.seq = parsed.seq;
  message.status = parsed.status;
  message.count = (parsed.status == TUNE_STATUS_OK) ? parsed.count : 0U;

  if (message.count > TUNE_MAX_PARAMS)
  {
    message.count = 0U;
    message.status = TUNE_STATUS_BAD_COUNT;
  }

  for (i = 0U; i < message.count; i++)
  {
    message.params[i] = parsed.params[i];
  }

  (void)TuneLink_SendPidMessage(&message);

  if ((parsed.status == TUNE_STATUS_OK) &&
      (parsed.control_mode != 0xFFU))
  {
    (void)ControlTask_PublishCommand(parsed.control_mode,
                                     parsed.target1,
                                     parsed.target2);
    s_debug_attitude_sent = 1U;
  }
}

/*
 * 功能：状态机 2——原地停止：进入时只发布一次 POSITION(0,0)
 * 输入：无
 * 输出：无
 *
 * POSITION + value1=0 + value2=0：
 *   - 位置外环目标位移 0（原地不前进）；
 *   - yaw 角度环目标 0（不转向）；
 *   - PID 收到 POSITION 会锁存编码器起点，因此保持进入瞬间的位置。
 * 只发布一次；队列忙时每个 20 ms 重试，成功后不再发送。
 */
static void ControlTask_StateHold(void)
{
  if (s_hold_applied != 0U)
  {
    return;
  }

  if (ControlTask_PublishHoldCommand() != 0U)
  {
    s_hold_applied = 1U;
  }
}

/*
 * 功能：把模式与两个 int16 参数打包并发布到 Controlqueue
 * 输入：queue_mode —— CONTROL_MODE_*；value1/value2 —— int16 参数
 * 输出：1 = 发布成功；0 = 队列已满或 Controlqueue 句柄无效
 *
 * 消息格式与 pid_task.c 的解析一致：
 *   bit47..46 模式，bit31..16 value1，bit15..0 value2；
 * CubeMX 队列项为 6 字节，STM32 小端，取 uint64_t 的低 6 字节。
 */
static uint8_t ControlTask_PublishCommand(uint8_t queue_mode,
                                          int16_t value1,
                                          int16_t value2)
{
  uint64_t message;

  message = ((uint64_t)(queue_mode & 0x3U) << 46)
            | ((uint64_t)(uint16_t)value1 << 16)
            | (uint64_t)(uint16_t)value2;

  if (ControlqueueHandle == NULL)
  {
    return 0U;
  }

  /* 深度 1 覆盖语义：丢掉未消费的旧命令，再写最新命令 */
  if (osMessageQueueGetCount(ControlqueueHandle) != 0U)
  {
    uint64_t discard;
    (void)osMessageQueueGet(ControlqueueHandle, &discard, NULL, 0U);
  }

  return (osMessageQueuePut(ControlqueueHandle, &message, 0U, 0U) == osOK)
         ? 1U : 0U;
}

/*
 * 功能：发布原地停止命令：POSITION，value1=0（不前进），value2=0（不转向）
 * 输入：无
 * 输出：1 = 发布成功；0 = 队列已满或 Controlqueue 句柄无效
 */
static uint8_t ControlTask_PublishHoldCommand(void)
{
  return ControlTask_PublishCommand((uint8_t)CONTROL_MODE_POSITION, 0, 0);
}

/*
 * 功能：把目标频率换算成 TIM11 ARR/CCR 并写入
 * 输入：frequency_hz —— 目标 PWM 频率（Hz）
 * 输出：无
 *
 * 公式：ARR = TIM11 计数时钟 / 频率 - 1；
 *       CCR = (ARR + 1) / 2，保持 50% 占空比。
 * ARR/CCR 已开启预装载，新值在下一个更新事件生效。
 * 调用者负责临界区；本函数只写寄存器。
 */
static void ControlTask_BuzzerSetFrequency(uint32_t frequency_hz)
{
  uint32_t autoreload;

  if (frequency_hz == 0U)
  {
    return;
  }

  autoreload = CONTROL_BUZZER_TIMER_CLOCK_HZ / frequency_hz;

  if (autoreload > 0U)
  {
    autoreload--;
  }

  if (autoreload > 65535U)
  {
    autoreload = 65535U;
  }

  __HAL_TIM_SET_AUTORELOAD(&htim11, autoreload);
  __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1,
                        (autoreload + 1U) / 2U);
}

/*
 * 功能：启动蜂鸣器 PWM（TIM11_CH1/PF7），起始 2500 Hz、50% 占空比
 * 输入：无
 * 输出：无
 *
 * 同一引脚 PF7/BEEP_LED 同时驱动蜂鸣器和 LED。
 */
static void ControlTask_BuzzerStart(void)
{
  taskENTER_CRITICAL();

  if (s_buzzer_on == 0U)
  {
    s_buzzer_frequency_hz = CONTROL_BUZZER_START_FREQ_HZ;

    ControlTask_BuzzerSetFrequency(s_buzzer_frequency_hz);

    /* 让新的 ARR/CCR 预装载值立即生效，再启动 PWM */
    htim11.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim11, TIM_FLAG_UPDATE);

    if (HAL_TIM_PWM_Start(&htim11, TIM_CHANNEL_1) == HAL_OK)
    {
      s_buzzer_on = 1U;
    }
    else
    {
      __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, 0U);
    }
  }

  taskEXIT_CRITICAL();
}

/*
 * 功能：关闭蜂鸣器 PWM（同时关闭同引脚 LED）
 * 输入：无
 * 输出：无
 */
static void ControlTask_BuzzerStop(void)
{
  taskENTER_CRITICAL();

  if (s_buzzer_on != 0U)
  {
    s_buzzer_on = 0U;

    (void)HAL_TIM_PWM_Stop(&htim11, TIM_CHANNEL_1);
    __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, 0U);
  }

  taskEXIT_CRITICAL();
}

/*
 * 功能：停止蜂鸣器并取消 1 s 软件定时器
 * 输入：无
 * 输出：无
 */
static void ControlTask_BuzzerCancel(void)
{
  if (s_buzzer_timer != NULL)
  {
    (void)osTimerStop(s_buzzer_timer);
  }

  ControlTask_BuzzerStop();
}

/*
 * 功能：蜂鸣器响 1 s（单次 FreeRTOS 软件定时器）
 * 输入：无
 * 输出：无
 */
static void ControlTask_BuzzerBeepOneSecond(void)
{
  if (s_buzzer_timer == NULL)
  {
    return;
  }

  /* 重新计时：先停定时器，再启动 PWM 和 1 s 单次定时器 */
  (void)osTimerStop(s_buzzer_timer);
  ControlTask_BuzzerStart();

  if (osTimerStart(s_buzzer_timer,
                   pdMS_TO_TICKS(CONTROL_RUN_BUZZER_MS)) != osOK)
  {
    ControlTask_BuzzerStop();
  }
}

/*
 * 功能：蜂鸣器频率扫描：每个 controlTask 周期把频率减小 50 Hz
 * 输入：无
 * 输出：无
 *
 * 2500 -> 2450 -> ... -> 50 Hz；减到 50 Hz 后保持。
 * ARR/CCR 已开启预装载，新值在下一个更新事件生效。
 */
static void ControlTask_BuzzerTick(void)
{
  taskENTER_CRITICAL();

  if (s_buzzer_on != 0U)
  {
    if (s_buzzer_frequency_hz > CONTROL_BUZZER_MIN_FREQ_HZ)
    {
      if (s_buzzer_frequency_hz >=
          (CONTROL_BUZZER_MIN_FREQ_HZ + CONTROL_BUZZER_FREQ_STEP_HZ))
      {
        s_buzzer_frequency_hz -= CONTROL_BUZZER_FREQ_STEP_HZ;
      }
      else
      {
        s_buzzer_frequency_hz = CONTROL_BUZZER_MIN_FREQ_HZ;
      }
    }

    ControlTask_BuzzerSetFrequency(s_buzzer_frequency_hz);
  }

  taskEXIT_CRITICAL();
}

/*
 * 功能：1 s 软件定时器回调：关闭蜂鸣器 PWM
 * 输入：argument —— 未使用
 * 输出：无
 *
 * 在 FreeRTOS 定时器任务上下文执行，只调用 HAL 的 PWM 停止，不调用阻塞 API。
 */
static void ControlTask_BuzzerTimerCallback(void *argument)
{
  (void)argument;
  ControlTask_BuzzerStop();
}

/*
 * 功能：KEY_UP EXTI 回调
 * 输入：GPIO_Pin —— 触发中断的引脚
 * 输出：无
 *
 * KEY0 改为 PE4 GPIO 轮询，由 ControlTask_UpdateKeyState 处理；
 * 这里只负责 KEY_UP 的运行状态循环。DEBUG 不进入 KEY_UP 循环。
 *
 * 另外转发 MPU6050 的 DRDY(PA15/EXTI15)：只启动 DMA 读，不做其它工作。
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  uint32_t now;

  /*
   * MPU6050 DRDY：1 kHz 高频路径。
   * 只启动 6 字节 I2C1 DMA 读后立即返回；换算、时间戳、释放 FASTIMUDONE
   * 全部在 DMA 完成中断里（mpu6050.c）完成。
   */
  if (GPIO_Pin == KEYSTART_Pin)
  {
    now = HAL_GetTick();
    if ((now - s_keystart_last_tick) < CONTROL_KEY_DEBOUNCE_MS)
    {
      return;
    }
    s_keystart_last_tick = now;

    /* released -> arm the selected mode */
    s_run_armed = 1U;

    if (currentstatemachine == CONTROL_STATE_HOLD)
    {
      s_stand_active    = 1U;
      s_stand_t0_ms     = now;
      s_stand_x0_m      = Encoder_GetPosition();
      s_stand_max_dev_m = 0.0f;
      s_stand_result    = 0U;
    }
    return;
  }
  if (GPIO_Pin == INT_Pin)
  {
    (void)MPU6050_StartRead();
    return;
  }

  if (GPIO_Pin == KEYMODE_Pin)
  {
    now = HAL_GetTick();
    if ((now - s_keymode_last_tick) < CONTROL_KEY_DEBOUNCE_MS)
    {
      return;
    }
    s_keymode_last_tick = now;
    s_run_armed = 0U;   /* switching mode disarms START */

    switch (currentstatemachine)
    {
      case CONTROL_STATE_HOLD:
        currentstatemachine = CONTROL_STATE_RUN;
        break;

      case CONTROL_STATE_RUN:
        currentstatemachine = CONTROL_STATE_SM4;
        break;

      case CONTROL_STATE_SM4:
        currentstatemachine = CONTROL_STATE_SM5;
        break;

      case CONTROL_STATE_SM5:
      case CONTROL_STATE_DEBUG:
      default:
        currentstatemachine = CONTROL_STATE_HOLD;
        break;
    }
  }
}

/*
 * 功能：状态机 3——前进 110 cm，F1~F8 检测到黑线后原地停车并蜂鸣 1 s
 * 输入：无
 * 输出：无
 *
 * 阶段：
 *   IDLE    : 发布一次 POSITION(1100,0)，成功后进入 DRIVING；
 *   DRIVING : 每个 20 ms 任务周期读取 s_front_line_mask（由
 *             ControlTask_Update() 轮询 F1~F8 后生成），任一位为 1
 *             表示检测到黑线；立即发布 POSITION(0,0) 原地停车，
 *             成功后进入 STOPPED 并启动 1 s 蜂鸣器定时器；
 *   STOPPED : 保持停车，等待 KEY_UP 切换到其他状态机。
 *
 * 位置命令发布失败（队列深度 1）时保持当前阶段，下个周期自动重试。
 */
static void ControlTask_StateRun(void)
{
  uint8_t i;

  switch (s_run_state)
  {
    case CONTROL_RUN_STATE_IDLE:
      /* 进入状态机 3：向前 110 cm，不转向 */
      if (ControlTask_PublishCommand((uint8_t)CONTROL_MODE_POSITION,
                                     (int16_t)CONTROL_RUN_FORWARD_MM,
                                     0) != 0U)
      {
        s_run_state = CONTROL_RUN_STATE_DRIVING;
      }
      break;

    case CONTROL_RUN_STATE_DRIVING:
      /*
       * F1~F8 原始电平已由 ControlTask_Update() 每 20 ms 更新到
       * s_front_sensor_levels[]，并按 LINE_SENSOR_ACTIVE_LEVEL 生成
       * s_front_line_mask（bit0=F1 ... bit7=F8，1=检测到黑线）。
       */
      s_run_last_front_mask = s_front_line_mask;

      if (s_front_line_mask != 0U)
      {
        /* 先下发原地停车；成功后才启动蜂鸣器，避免边跑边响 */
        if (ControlTask_PublishHoldCommand() != 0U)
        {
          s_run_black_mask = s_front_line_mask;

          /* 保存触发瞬间的 F1~F8 原始电平，便于调试 */
          for (i = 0U; i < LINE_SENSOR_COUNT; i++)
          {
            s_run_trigger_levels[i] = s_front_sensor_levels[i];
          }

          s_run_state = CONTROL_RUN_STATE_STOPPED;
          ControlTask_BuzzerBeepOneSecond();
        }
      }
      break;

    case CONTROL_RUN_STATE_STOPPED:
    default:
      /* 已原地停车，蜂鸣器由 1 s 软件定时器自动关闭 */
      break;
  }
}

/*
 * 功能：把 8 路光电掩码转换成加权中心位置
 * 输入：mask —— bit0=x1 ... bit7=x8；
 *       position_sign —— 传感器排列方向修正（+1 或 -1）；
 *       center_mm —— 输出中心位置，mm
 * 输出：1 = 至少一路检测到线；0 = 没有检测到线
 *
 * 传感器按等间距 LINE_SENSOR_PITCH_MM 排列，中心在 3.5 号位置：
 *   x1=-3.5*pitch, x2=-2.5*pitch, ... x8=+3.5*pitch。
 */
static uint8_t ControlTask_LineWeightedCenter(uint8_t mask,
                                              float position_sign,
                                              float *center_mm)
{
  uint32_t i;
  uint32_t count = 0U;
  float sum = 0.0f;

  if ((mask == 0U) || (center_mm == NULL))
  {
    return 0U;
  }

  for (i = 0U; i < LINE_SENSOR_COUNT; i++)
  {
    if ((mask & (uint8_t)(1U << i)) != 0U)
    {
      sum += (((float)i - 3.5f) * LINE_SENSOR_PITCH_MM) * position_sign;
      count++;
    }
  }

  if (count == 0U)
  {
    return 0U;
  }

  *center_mm = sum / (float)count;
  return 1U;
}

/*
 * 功能：浮点四舍五入并饱和到 int16
 * 输入：value —— 浮点值
 * 输出：四舍五入后的 int16
 */
static int16_t ControlTask_ToInt16(float value)
{
  int32_t result;

  result = (int32_t)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));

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
 * 功能：状态机 4 进入时复位
 * 输入：无
 * 输出：无
 */
static void ControlTask_Sm4Reset(void)
{
  s_sm4_state = CONTROL_SM4_STRAIGHT_1;
  s_sm4_command_sent = 0U;
  s_sm4_front_detected = (s_front_line_mask != 0U) ? 1U : 0U;
  s_sm4_front_prev_detected = s_sm4_front_detected;
  s_sm4_front_seen = 0U;
  s_sm4_align_good_frames = 0U;
  s_sm4_phase_tick = HAL_GetTick();
  s_sm4_align_error_mm = 0.0f;

  s_lf_start_valid = 0U;
}

/*
 * 功能：切换状态机 4 的内部阶段
 * 输入：phase —— 目标阶段
 * 输出：无
 */
static void ControlTask_Sm4EnterPhase(Control_Sm4State_t phase)
{
  s_sm4_state = phase;
  s_sm4_command_sent = 0U;
  s_sm4_phase_tick = HAL_GetTick();

  if (phase == CONTROL_SM4_ALIGN)
  {
    s_sm4_align_good_frames = 0U;
    s_sm4_align_error_mm = 0.0f;
  }
  else if ((phase == CONTROL_SM4_STRAIGHT_1) ||
           (phase == CONTROL_SM4_STRAIGHT_2))
  {
    /* 每个直行段重新等待“黑线出现”的上升沿 */
    s_sm4_front_seen = 0U;
  }
  else if ((phase == CONTROL_SM4_FOLLOW_1) ||
           (phase == CONTROL_SM4_FOLLOW_2))
  {
    /* 每次开始巡线记录共模编码器起点，用于末段降速 */
    ControlTask_LineFollowStart();
  }
}

/*
 * 功能：开始一段巡线时记录共模编码器起点
 * 输入：无
 * 输出：无
 *
 * 状态机 4/5 每次进入 FOLLOW_1/FOLLOW_2 都调用一次；之后
 * ControlTask_LineFollow() 每 20 ms 用当前共模位置与这里记录的起点比较。
 */
static void ControlTask_LineFollowStart(void)
{
  s_lf_start_position_m = ControlTask_GetCommonPositionM();
  s_lf_start_valid = 1U;
}

/*
 * 功能：巡线（状态机 4/5 共用）：前后加权中心 -> 共模/差模偏差 -> 速度/yaw rate
 * 输入：无
 * 输出：无
 *
 * 共模偏差 common = (前中心 + 后中心)/2，表示整车横向偏离；
 * 差模偏差 diff   = 前中心 - 后中心，表示车身相对黑线的方向偏差。
 *
 * 转向角速度：yaw = Kp_yaw * (common + W_diff * diff)，正比例 P；
 * 前进速度  ：V = V_base - Kp_speed * (|common| + W_speed*|diff|)，
 *             误差越大速度越低（反比例），并限制最小值；
 *             末段：共模行进 30π cm 后，最大速度线性降到 40π cm 的 50%。
 *
 * 两个目标通过 SPEED 模式发布：value1=速度(mm/s)，value2=yaw rate(°/s)。
 */
static void ControlTask_LineFollow(void)
{
  float front_center = 0.0f;
  float rear_center = 0.0f;
  float common;
  float diff;
  float common_error;
  float diff_error;
  float steer_mm;
  float error_mag;
  float speed;
  float max_speed;
  float travel_m;
  float slow_scale;
  float yaw_rate;
  uint8_t front_valid;
  uint8_t rear_valid;

  /*
   * 巡线末段降速：每次开始巡线记录起点，之后按共模行进距离
   * 从 30π cm 到 40π cm 把最大速度线性降到 50%。
   */
  if (s_lf_start_valid == 0U)
  {
    ControlTask_LineFollowStart();
  }

  travel_m = fabsf(ControlTask_GetCommonPositionM() - s_lf_start_position_m);

  if (travel_m >= CONTROL_LF_SLOWDOWN_END_M)
  {
    slow_scale = CONTROL_LF_SLOWDOWN_MIN_SCALE;
  }
  else if (travel_m > CONTROL_LF_SLOWDOWN_START_M)
  {
    slow_scale = 1.0f -
        ((1.0f - CONTROL_LF_SLOWDOWN_MIN_SCALE) *
         (travel_m - CONTROL_LF_SLOWDOWN_START_M) /
         (CONTROL_LF_SLOWDOWN_END_M - CONTROL_LF_SLOWDOWN_START_M));
  }
  else
  {
    slow_scale = 1.0f;
  }

  max_speed = CONTROL_LF_MAX_SPEED_MM_S * slow_scale;
  if (max_speed < CONTROL_LF_MIN_SPEED_MM_S)
  {
    max_speed = CONTROL_LF_MIN_SPEED_MM_S;
  }

  front_valid = ControlTask_LineWeightedCenter(s_front_line_mask,
                                               CONTROL_LF_FRONT_POS_SIGN,
                                               &front_center);
  rear_valid = ControlTask_LineWeightedCenter(s_back_line_mask,
                                              CONTROL_LF_REAR_POS_SIGN,
                                              &rear_center);

  if ((front_valid == 0U) && (rear_valid == 0U))
  {
    /* 前后都丢线：先停车，等待下一帧/状态处理 */
    (void)ControlTask_PublishCommand((uint8_t)CONTROL_MODE_SPEED, 0, 0);
    return;
  }

  if ((front_valid != 0U) && (rear_valid != 0U))
  {
    common = (front_center + rear_center) * 0.5f;
    diff = front_center - rear_center;
  }
  else if (front_valid != 0U)
  {
    common = front_center;
    diff = 0.0f;
  }
  else
  {
    common = rear_center;
    diff = 0.0f;
  }

  common_error = common - CONTROL_LF_COMMON_TARGET_MM;
  diff_error = diff - CONTROL_LF_DIFF_TARGET_MM;

  /* 转向：共模 + 差模综合偏差，正比例 P */
  steer_mm = common_error
             + (CONTROL_LF_STEER_DIFF_WEIGHT * diff_error);
  yaw_rate = CONTROL_LF_YAW_KP * steer_mm * CONTROL_LF_STEER_SIGN;
  yaw_rate = PID_Clamp(yaw_rate, CONTROL_LF_MAX_RATE_DPS);

  /* 速度：误差越大速度越低（反比例 P），限制在 [min, 动态 max] */
  error_mag = fabsf(common_error)
              + (CONTROL_LF_SPEED_DIFF_WEIGHT * fabsf(diff_error));
  speed = CONTROL_LF_BASE_SPEED_MM_S
          - (CONTROL_LF_SPEED_KP * error_mag);
  speed = PID_Clamp(speed, max_speed);
  if (speed < CONTROL_LF_MIN_SPEED_MM_S)
  {
    speed = CONTROL_LF_MIN_SPEED_MM_S;
  }

  (void)ControlTask_PublishCommand((uint8_t)CONTROL_MODE_SPEED,
                                   ControlTask_ToInt16(speed),
                                   ControlTask_ToInt16(yaw_rate));
}

/*
 * 功能：状态机 4 对齐：前后加权中心差 -> P -> SPEED(0, yaw rate)
 * 输入：无
 * 输出：无
 *
 * align_error = (前中心 - 后中心) - alinetarget * LINE_SENSOR_PITCH_MM；
 * yaw_rate = Kp_align * align_error * 方向修正；
 * 速度模式发布 value1=0（不前进），value2=yaw rate（原地转向）。
 * alinetarget 的单位是“光电间距个数”，例如 1.0 表示差 1 个探头间距。
 * 连续 CONTROL_ALIGN_SETTLE_FRAMES 帧 |align_error| <= 容差即认为对齐。
 */
static void ControlTask_Sm4Align(void)
{
  float front_center = 0.0f;
  float rear_center = 0.0f;
  float target_mm;
  float error;
  float yaw_rate;
  uint8_t front_valid;
  uint8_t rear_valid;

  front_valid = ControlTask_LineWeightedCenter(s_front_line_mask,
                                               CONTROL_LF_FRONT_POS_SIGN,
                                               &front_center);
  rear_valid = ControlTask_LineWeightedCenter(s_back_line_mask,
                                              CONTROL_LF_REAR_POS_SIGN,
                                              &rear_center);

  if ((front_valid == 0U) || (rear_valid == 0U))
  {
    /* 前后任一排没看到线：停止转向，等待下一帧 */
    (void)ControlTask_PublishCommand((uint8_t)CONTROL_MODE_SPEED, 0, 0);
    s_sm4_align_good_frames = 0U;
    return;
  }

  target_mm = alinetarget * LINE_SENSOR_PITCH_MM;
  error = (front_center - rear_center) - target_mm;
  s_sm4_align_error_mm = error;

  if (fabsf(s_sm4_align_error_mm) <= CONTROL_ALIGN_TOLERANCE_MM)
  {
    if (s_sm4_align_good_frames < CONTROL_ALIGN_SETTLE_FRAMES)
    {
      s_sm4_align_good_frames++;
    }
  }
  else
  {
    s_sm4_align_good_frames = 0U;
  }

  if (s_sm4_align_good_frames >= CONTROL_ALIGN_SETTLE_FRAMES)
  {
    /* 连续 10 帧对齐成功：停止转向，开始第二段直行 */
    (void)ControlTask_PublishCommand((uint8_t)CONTROL_MODE_SPEED, 0, 0);
    ControlTask_Sm4EnterPhase(CONTROL_SM4_STRAIGHT_2);
    return;
  }

  yaw_rate = CONTROL_ALIGN_KP * error * CONTROL_ALIGN_STEER_SIGN;
  yaw_rate = PID_Clamp(yaw_rate, CONTROL_ALIGN_MAX_RATE_DPS);

  (void)ControlTask_PublishCommand((uint8_t)CONTROL_MODE_SPEED,
                                   0,
                                   ControlTask_ToInt16(yaw_rate));
}

/*
 * 功能：状态机 4：直行 110 -> 巡线 -> 丢线后退 5cm -> 对齐 -> 直行 110
 *       -> 巡线 -> 第二次丢线停车
 * 输入：无
 * 输出：无
 *
 * 阶段：
 *   STRAIGHT_1 : POSITION(1100,0)，等待前轮检测结果上升沿 -> FOLLOW_1；
 *   FOLLOW_1   : 巡线；前轮检测结果下降沿 -> REVERSE；
 *   REVERSE    : POSITION(-50,0)，等待固定时间让后退完成；
 *   ALIGN      : 前后加权中心差 - alinetarget 做 P，SPEED(0, yaw rate)；
 *                连续 10 帧在容差内 -> STRAIGHT_2；
 *   STRAIGHT_2 : POSITION(1100,0)，等待前轮检测结果上升沿 -> FOLLOW_2；
 *   FOLLOW_2   : 巡线；第二次前轮检测结果下降沿 -> STOPPING；
 *   STOPPING   : POSITION(0,0) 原地停车 -> DONE。
 *
 * 每次前轮检测结果 0->1（出现）或 1->0（消失）都触发一次 1 s 蜂鸣器。
 */
static void ControlTask_StateSm4(void)
{
  uint8_t front_rising;
  uint8_t front_falling;

  /* 每个周期保存当前前轮“是否检测到黑线”的结果 */
  s_sm4_front_detected = (s_front_line_mask != 0U) ? 1U : 0U;

  front_rising = ((s_sm4_front_detected != 0U) &&
                  (s_sm4_front_prev_detected == 0U)) ? 1U : 0U;
  front_falling = ((s_sm4_front_detected == 0U) &&
                   (s_sm4_front_prev_detected != 0U)) ? 1U : 0U;

  /* 黑线出现或消失：触发 1 s 蜂鸣器频率扫描 */
  if ((front_rising != 0U) || (front_falling != 0U))
  {
    ControlTask_BuzzerBeepOneSecond();
  }

  /* 出现上升沿后锁存，供直行阶段使用（避免命令还没发出去就丢边沿） */
  if (front_rising != 0U)
  {
    s_sm4_front_seen = 1U;
  }

  switch (s_sm4_state)
  {
    case CONTROL_SM4_STRAIGHT_1:
      if (s_sm4_command_sent == 0U)
      {
        if (ControlTask_PublishCommand((uint8_t)CONTROL_MODE_POSITION,
                                       (int16_t)CONTROL_SM4_FORWARD_MM,
                                       0) != 0U)
        {
          s_sm4_command_sent = 1U;
        }
      }
      else if (s_sm4_front_seen != 0U)
      {
        ControlTask_Sm4EnterPhase(CONTROL_SM4_FOLLOW_1);
      }
      break;

    case CONTROL_SM4_FOLLOW_1:
      if (front_falling != 0U)
      {
        ControlTask_Sm4EnterPhase(CONTROL_SM4_REVERSE);
      }
      else
      {
        ControlTask_LineFollow();
      }
      break;

    case CONTROL_SM4_REVERSE:
      if (s_sm4_command_sent == 0U)
      {
        if (ControlTask_PublishCommand((uint8_t)CONTROL_MODE_POSITION,
                                       (int16_t)CONTROL_SM4_REVERSE_MM,
                                       0) != 0U)
        {
          s_sm4_command_sent = 1U;
          s_sm4_phase_tick = HAL_GetTick();
        }
      }
      else if ((HAL_GetTick() - s_sm4_phase_tick) >=
               CONTROL_SM4_REVERSE_WAIT_MS)
      {
        ControlTask_Sm4EnterPhase(CONTROL_SM4_ALIGN);
      }
      break;

    case CONTROL_SM4_ALIGN:
      ControlTask_Sm4Align();
      break;

    case CONTROL_SM4_STRAIGHT_2:
      if (s_sm4_command_sent == 0U)
      {
        if (ControlTask_PublishCommand((uint8_t)CONTROL_MODE_POSITION,
                                       (int16_t)CONTROL_SM4_FORWARD_MM,
                                       0) != 0U)
        {
          s_sm4_command_sent = 1U;
        }
      }
      else if (s_sm4_front_seen != 0U)
      {
        ControlTask_Sm4EnterPhase(CONTROL_SM4_FOLLOW_2);
      }
      break;

    case CONTROL_SM4_FOLLOW_2:
      if (front_falling != 0U)
      {
        ControlTask_Sm4EnterPhase(CONTROL_SM4_STOPPING);
      }
      else
      {
        ControlTask_LineFollow();
      }
      break;

    case CONTROL_SM4_STOPPING:
      if (s_sm4_command_sent == 0U)
      {
        if (ControlTask_PublishHoldCommand() != 0U)
        {
          s_sm4_state = CONTROL_SM4_DONE;
        }
      }
      break;

    case CONTROL_SM4_DONE:
    default:
      break;
  }

  s_sm4_front_prev_detected = s_sm4_front_detected;
}

/*
 * 功能：读取左右编码器累计值并换算成共模位置（m）
 * 输入：无
 * 输出：共模位置（m）
 *
 * Encoder_GetLeftTotal/RightTotal 在 PID 中环 50 Hz 由 Encoder_Update()
 * 更新；controlTask 只读，不修改编码器状态。
 */
static float ControlTask_GetCommonPositionM(void)
{
  float left = (float)Encoder_GetLeftTotal();
  float right = (float)Encoder_GetRightTotal();

  return (left + right) * 0.5f * ENCODER_METERS_PER_COUNT;
}

/*
 * 功能：把角度归一化到 [-180, 180)
 * 输入：angle —— 角度，deg
 * 输出：归一化后的角度
 */
static float ControlTask_Wrap180(float angle)
{
  float wrapped = fmodf(angle + 180.0f, 360.0f);

  if (wrapped < 0.0f)
  {
    wrapped += 360.0f;
  }

  return wrapped - 180.0f;
}

/*
 * 功能：状态机 5 进入时复位
 * 输入：无
 * 输出：无
 */
static void ControlTask_Sm5Reset(void)
{
  s_sm5_state = CONTROL_SM5_WAIT_START;
  s_sm5_command_sent = 0U;
  s_sm5_front_detected = (s_front_line_mask != 0U) ? 1U : 0U;
  s_sm5_front_prev_detected = s_sm5_front_detected;
  s_sm5_front_seen = 0U;
  s_sm5_align_good_frames = 0U;
  s_sm5_cycle_index = 0U;
  s_sm5_position_yaw_valid = 0U;
  s_sm5_yaw_zero_known = 0U;
  s_sm5_turn_good_frames = 0U;
  s_sm5_phase_tick = HAL_GetTick();
  s_sm5_segment_start_m = 0.0f;
  s_sm5_segment_target_m = 0.0f;
  s_sm5_segment_tolerance_m = 0.0f;
  s_sm5_yaw_zero_deg = 0.0f;
  s_sm5_target_yaw_deg = 0.0f;
  s_sm5_heading_0p1deg = 0;

  s_lf_start_valid = 0U;
}

/*
 * 功能：切换状态机 5 内部阶段
 * 输入：phase —— 目标阶段
 * 输出：无
 */
static void ControlTask_Sm5EnterPhase(Control_Sm5State_t phase)
{
  s_sm5_state = phase;
  s_sm5_command_sent = 0U;
  s_sm5_phase_tick = HAL_GetTick();

  switch (phase)
  {
    case CONTROL_SM5_WAIT_START:
    case CONTROL_SM5_ALIGN:
    case CONTROL_SM5_FOLLOW_1:
    case CONTROL_SM5_FOLLOW_2:
      s_sm5_position_yaw_valid = 0U;
      break;

    case CONTROL_SM5_SEARCH_SPEED_1:
    case CONTROL_SM5_SEARCH_SPEED_2:
      s_sm5_position_yaw_valid = 0U;
      s_sm5_front_seen = 0U;
      break;

    case CONTROL_SM5_STRAIGHT_1:
    case CONTROL_SM5_STRAIGHT_2:
      s_sm5_front_seen = 0U;
      break;

    default:
      break;
  }

  if (phase == CONTROL_SM5_ALIGN)
  {
    s_sm5_align_good_frames = 0U;
  }
  else if ((phase == CONTROL_SM5_FOLLOW_1) ||
           (phase == CONTROL_SM5_FOLLOW_2))
  {
    /* 每次开始巡线记录共模编码器起点，用于末段降速 */
    ControlTask_LineFollowStart();
  }
}

/*
 * 功能：开始一个相对转角阶段
 * 输入：phase —— 转角阶段；delta_0p1deg —— 相对角度，0.1° 单位
 * 输出：无
 *
 * 如果 PID 当前不在 POSITION（position_yaw_valid=0），第一条 POSITION
 * 命令会把当前航向锁为 yaw 零点，因此目标角就是 delta；
 * 如果已经在 POSITION，yaw 零点保持，目标角累加 delta。
 */
static void ControlTask_Sm5StartTurn(Control_Sm5State_t phase,
                                     int16_t delta_0p1deg)
{
  if (s_sm5_position_yaw_valid == 0U)
  {
    s_sm5_heading_0p1deg = delta_0p1deg;
  }
  else
  {
    s_sm5_heading_0p1deg += delta_0p1deg;
  }

  s_sm5_turn_good_frames = 0U;
  ControlTask_Sm5EnterPhase(phase);
}

/*
 * 功能：POSITION 命令入队成功后，更新 yaw 零点与绝对目标角
 * 输入：无
 * 输出：无
 *
 * PID 只在从其他模式第一次进入 POSITION 时把当前 yaw 锁为 0；
 * 这里在第一条 POSITION 命令入队后记录当时的 yaw 作为零点。
 * 之后的绝对目标 = 零点 + heading * 0.1°，与 PID 的 yaw 角度环一致；
 * 这样即使直行结束时还有航向残差，转角阶段也会等到真正的绝对目标，
 * 不会出现“当前 yaw + 转角”永远追不上 PID 目标的问题。
 */
static void ControlTask_Sm5OnPositionCommandSent(void)
{
  IMU_Data_t imu;

  if (s_sm5_position_yaw_valid == 0U)
  {
    IMU_GetData(&imu);
    if (imu.valid != 0U)
    {
      s_sm5_yaw_zero_deg = imu.yaw_deg;
      s_sm5_yaw_zero_known = 1U;
    }
    else
    {
      s_sm5_yaw_zero_known = 0U;
    }
  }

  s_sm5_position_yaw_valid = 1U;

  if (s_sm5_yaw_zero_known != 0U)
  {
    s_sm5_target_yaw_deg =
        ControlTask_Wrap180(s_sm5_yaw_zero_deg +
                            ((float)s_sm5_heading_0p1deg * 0.1f));
  }
}

/*
 * 功能：执行转角阶段：POSITION(0, heading)，等 IMU yaw 到达绝对目标
 * 输入：next_phase —— 转角完成后的阶段
 * 输出：无
 */
static void ControlTask_Sm5TurnTick(Control_Sm5State_t next_phase)
{
  IMU_Data_t imu;
  float error;

  if (s_sm5_command_sent == 0U)
  {
    if (ControlTask_PublishCommand((uint8_t)CONTROL_MODE_POSITION,
                                   0,
                                   s_sm5_heading_0p1deg) != 0U)
    {
      s_sm5_command_sent = 1U;
      ControlTask_Sm5OnPositionCommandSent();
    }
    return;
  }

  IMU_GetData(&imu);
  if (imu.valid == 0U)
  {
    return;
  }

  if (s_sm5_yaw_zero_known == 0U)
  {
    s_sm5_yaw_zero_deg = imu.yaw_deg;
    s_sm5_yaw_zero_known = 1U;
    s_sm5_target_yaw_deg =
        ControlTask_Wrap180(s_sm5_yaw_zero_deg +
                            ((float)s_sm5_heading_0p1deg * 0.1f));
  }

  error = ControlTask_Wrap180(s_sm5_target_yaw_deg - imu.yaw_deg);
  if (fabsf(error) <= CONTROL_SM5_TURN_TOLERANCE_DEG)
  {
    if (s_sm5_turn_good_frames < CONTROL_SM5_TURN_SETTLE_FRAMES)
    {
      s_sm5_turn_good_frames++;
    }

    if (s_sm5_turn_good_frames >= CONTROL_SM5_TURN_SETTLE_FRAMES)
    {
      ControlTask_Sm5EnterPhase(next_phase);
    }
  }
  else
  {
    s_sm5_turn_good_frames = 0U;
  }
}

/*
 * 功能：检查当前位置段是否到达编码器目标
 * 输入：无
 * 输出：1 = 已到达（误差小于该段容差）；0 = 未到达
 */
static uint8_t ControlTask_Sm5DistanceReached(void)
{
  float current_m;

  if (s_sm5_command_sent == 0U)
  {
    return 0U;
  }

  current_m = ControlTask_GetCommonPositionM();

  if (fabsf(current_m - s_sm5_segment_target_m) <=
      s_sm5_segment_tolerance_m)
  {
    return 1U;
  }

  return 0U;
}

/*
 * 功能：速度模式直行找线
 * 输入：follow_phase —— 看到黑线后进入的巡线阶段
 * 输出：无
 */
static void ControlTask_Sm5SearchTick(Control_Sm5State_t follow_phase)
{
  if ((s_sm5_front_seen != 0U) ||
      (s_sm5_front_detected != 0U))
  {
    ControlTask_Sm5EnterPhase(follow_phase);
    ControlTask_LineFollow();
    return;
  }

  if (s_sm5_command_sent == 0U)
  {
    if (ControlTask_PublishCommand((uint8_t)CONTROL_MODE_SPEED,
                                   (int16_t)CONTROL_SM5_SEARCH_SPEED_MM_S,
                                   0) != 0U)
    {
      s_sm5_command_sent = 1U;
    }
  }
}

/*
 * 功能：状态机 5 启动对齐（只执行一次）
 * 输入：无
 * 输出：无
 *
 * 与状态机 4 使用相同的前后加权中心差 - alinetarget 的 P 控制；
 * 连续 CONTROL_ALIGN_SETTLE_FRAMES 帧在容差内认为对齐。
 */
static void ControlTask_Sm5Align(void)
{
  float front_center = 0.0f;
  float rear_center = 0.0f;
  float target_mm;
  float error;
  float yaw_rate;
  uint8_t front_valid;
  uint8_t rear_valid;

  front_valid = ControlTask_LineWeightedCenter(s_front_line_mask,
                                               CONTROL_LF_FRONT_POS_SIGN,
                                               &front_center);
  rear_valid = ControlTask_LineWeightedCenter(s_back_line_mask,
                                              CONTROL_LF_REAR_POS_SIGN,
                                              &rear_center);

  if ((front_valid == 0U) || (rear_valid == 0U))
  {
    (void)ControlTask_PublishCommand((uint8_t)CONTROL_MODE_SPEED, 0, 0);
    s_sm5_align_good_frames = 0U;
    return;
  }

  target_mm = alinetarget * LINE_SENSOR_PITCH_MM;
  error = (front_center - rear_center) - target_mm;

  if (fabsf(error) <= CONTROL_ALIGN_TOLERANCE_MM)
  {
    if (s_sm5_align_good_frames < CONTROL_ALIGN_SETTLE_FRAMES)
    {
      s_sm5_align_good_frames++;
    }
  }
  else
  {
    s_sm5_align_good_frames = 0U;
  }

  if (s_sm5_align_good_frames >= CONTROL_ALIGN_SETTLE_FRAMES)
  {
    (void)ControlTask_PublishCommand((uint8_t)CONTROL_MODE_SPEED, 0, 0);

    s_sm5_cycle_index = 0U;
    ControlTask_Sm5StartTurn(CONTROL_SM5_TURN_RIGHT,
                             (int16_t)(-CONTROL_SM5_TURN_0P1DEG));
    return;
  }

  yaw_rate = CONTROL_ALIGN_KP * error * CONTROL_ALIGN_STEER_SIGN;
  yaw_rate = PID_Clamp(yaw_rate, CONTROL_ALIGN_MAX_RATE_DPS);

  (void)ControlTask_PublishCommand((uint8_t)CONTROL_MODE_SPEED,
                                   0,
                                   ControlTask_ToInt16(yaw_rate));
}

/*
 * 功能：状态机 5：四次 zigzag + 巡线
 * 输入：无
 * 输出：无
 *
 * 1. 进入后原地保持 1 s，然后对齐一次；
 * 2. 右转 atan(1.25)≈51.34°，直行 130 cm：
 *      途中出现黑线 -> 巡线；到 130 cm 未出现 -> 左转同角度，
 *      SPEED 模式直行找线；
 * 3. 巡线到前轮丢线 -> 后退 5 cm -> 左转 atan(1.25)；
 * 4. 直行 130 cm：
 *      途中出现黑线 -> 巡线；到点未出现 -> 右转同角度，
 *      SPEED 模式直行找线；
 * 5. 第二次巡线丢线后，一个周期结束；连续执行 4 次，最后 POSITION(0,0)。
 *
 * 130 cm 终点由编码器共模位置判断：到点误差 < 3 cm；
 * 后退 5 cm 使用 1 cm 容差。
 */
static void ControlTask_StateSm5(void)
{
  uint8_t front_rising;
  uint8_t front_falling;

  s_sm5_front_detected = (s_front_line_mask != 0U) ? 1U : 0U;

  front_rising = ((s_sm5_front_detected != 0U) &&
                  (s_sm5_front_prev_detected == 0U)) ? 1U : 0U;
  front_falling = ((s_sm5_front_detected == 0U) &&
                   (s_sm5_front_prev_detected != 0U)) ? 1U : 0U;

  if ((front_rising != 0U) || (front_falling != 0U))
  {
    ControlTask_BuzzerBeepOneSecond();
  }

  if (front_rising != 0U)
  {
    s_sm5_front_seen = 1U;
  }

  switch (s_sm5_state)
  {
    case CONTROL_SM5_WAIT_START:
      if (s_sm5_command_sent == 0U)
      {
        if (ControlTask_PublishHoldCommand() != 0U)
        {
          s_sm5_command_sent = 1U;
          s_sm5_phase_tick = HAL_GetTick();
        }
      }
      else if ((HAL_GetTick() - s_sm5_phase_tick) >=
               CONTROL_SM5_START_WAIT_MS)
      {
        ControlTask_Sm5EnterPhase(CONTROL_SM5_ALIGN);
      }
      break;

    case CONTROL_SM5_ALIGN:
      ControlTask_Sm5Align();
      break;

    case CONTROL_SM5_TURN_RIGHT:
      ControlTask_Sm5TurnTick(CONTROL_SM5_STRAIGHT_1);
      break;

    case CONTROL_SM5_STRAIGHT_1:
      if (s_sm5_command_sent == 0U)
      {
        if (ControlTask_PublishCommand((uint8_t)CONTROL_MODE_POSITION,
                                       (int16_t)CONTROL_SM5_STRAIGHT_MM,
                                       s_sm5_heading_0p1deg) != 0U)
        {
          s_sm5_command_sent = 1U;
          s_sm5_segment_start_m = ControlTask_GetCommonPositionM();
          s_sm5_segment_target_m =
              s_sm5_segment_start_m +
              ((float)CONTROL_SM5_STRAIGHT_MM / 1000.0f);
          s_sm5_segment_tolerance_m = CONTROL_SM5_ENDPOINT_TOLERANCE_M;
          ControlTask_Sm5OnPositionCommandSent();
        }
      }
      else if (s_sm5_front_seen != 0U)
      {
        ControlTask_Sm5EnterPhase(CONTROL_SM5_FOLLOW_1);
        ControlTask_LineFollow();
      }
      else if (ControlTask_Sm5DistanceReached() != 0U)
      {
        ControlTask_Sm5StartTurn(CONTROL_SM5_TURN_LEFT_SEARCH,
                                 (int16_t)CONTROL_SM5_TURN_0P1DEG);
      }
      break;

    case CONTROL_SM5_TURN_LEFT_SEARCH:
      ControlTask_Sm5TurnTick(CONTROL_SM5_SEARCH_SPEED_1);
      break;

    case CONTROL_SM5_SEARCH_SPEED_1:
      ControlTask_Sm5SearchTick(CONTROL_SM5_FOLLOW_1);
      break;

    case CONTROL_SM5_FOLLOW_1:
      if (front_falling != 0U)
      {
        ControlTask_Sm5EnterPhase(CONTROL_SM5_REVERSE);
      }
      else
      {
        ControlTask_LineFollow();
      }
      break;

    case CONTROL_SM5_REVERSE:
      if (s_sm5_command_sent == 0U)
      {
        if (s_sm5_position_yaw_valid == 0U)
        {
          s_sm5_heading_0p1deg = 0;
        }

        if (ControlTask_PublishCommand((uint8_t)CONTROL_MODE_POSITION,
                                       (int16_t)CONTROL_SM5_REVERSE_MM,
                                       s_sm5_heading_0p1deg) != 0U)
        {
          s_sm5_command_sent = 1U;
          s_sm5_segment_start_m = ControlTask_GetCommonPositionM();
          s_sm5_segment_target_m =
              s_sm5_segment_start_m +
              ((float)CONTROL_SM5_REVERSE_MM / 1000.0f);
          s_sm5_segment_tolerance_m = CONTROL_SM5_REVERSE_TOLERANCE_M;
          ControlTask_Sm5OnPositionCommandSent();
        }
      }
      else if (ControlTask_Sm5DistanceReached() != 0U)
      {
        ControlTask_Sm5StartTurn(CONTROL_SM5_TURN_LEFT_2,
                                 (int16_t)CONTROL_SM5_TURN_0P1DEG);
      }
      break;

    case CONTROL_SM5_TURN_LEFT_2:
      ControlTask_Sm5TurnTick(CONTROL_SM5_STRAIGHT_2);
      break;

    case CONTROL_SM5_STRAIGHT_2:
      if (s_sm5_command_sent == 0U)
      {
        if (ControlTask_PublishCommand((uint8_t)CONTROL_MODE_POSITION,
                                       (int16_t)CONTROL_SM5_STRAIGHT_MM,
                                       s_sm5_heading_0p1deg) != 0U)
        {
          s_sm5_command_sent = 1U;
          s_sm5_segment_start_m = ControlTask_GetCommonPositionM();
          s_sm5_segment_target_m =
              s_sm5_segment_start_m +
              ((float)CONTROL_SM5_STRAIGHT_MM / 1000.0f);
          s_sm5_segment_tolerance_m = CONTROL_SM5_ENDPOINT_TOLERANCE_M;
          ControlTask_Sm5OnPositionCommandSent();
        }
      }
      else if (s_sm5_front_seen != 0U)
      {
        ControlTask_Sm5EnterPhase(CONTROL_SM5_FOLLOW_2);
        ControlTask_LineFollow();
      }
      else if (ControlTask_Sm5DistanceReached() != 0U)
      {
        ControlTask_Sm5StartTurn(CONTROL_SM5_TURN_RIGHT_SEARCH,
                                 (int16_t)(-CONTROL_SM5_TURN_0P1DEG));
      }
      break;

    case CONTROL_SM5_TURN_RIGHT_SEARCH:
      ControlTask_Sm5TurnTick(CONTROL_SM5_SEARCH_SPEED_2);
      break;

    case CONTROL_SM5_SEARCH_SPEED_2:
      ControlTask_Sm5SearchTick(CONTROL_SM5_FOLLOW_2);
      break;

    case CONTROL_SM5_FOLLOW_2:
      if (front_falling != 0U)
      {
        s_sm5_cycle_index++;

        if (s_sm5_cycle_index < CONTROL_SM5_CYCLE_COUNT)
        {
          ControlTask_Sm5StartTurn(CONTROL_SM5_TURN_RIGHT,
                                   (int16_t)(-CONTROL_SM5_TURN_0P1DEG));
        }
        else
        {
          ControlTask_Sm5EnterPhase(CONTROL_SM5_STOPPING);
        }
      }
      else
      {
        ControlTask_LineFollow();
      }
      break;

    case CONTROL_SM5_STOPPING:
      if (s_sm5_command_sent == 0U)
      {
        if (ControlTask_PublishHoldCommand() != 0U)
        {
          s_sm5_command_sent = 1U;
          s_sm5_state = CONTROL_SM5_DONE;
        }
      }
      break;

    case CONTROL_SM5_DONE:
      break;

    default:
      break;
  }

  s_sm5_front_prev_detected = s_sm5_front_detected;
}

/*
 * 功能：停止状态处理（当前为空）
 * 输入：无
 * 输出：无
 */
static void ControlTask_StateStop(void)
{
  /* TODO: 发送停止命令，等待复位/重新启动。 */
}

/*
 * 功能：延时到下一个主控任务节拍（绝对 tick，避免累计误差）
 * 输入：无
 * 输出：无
 */
static void ControlTask_DelayUntil(void)
{
  s_control_wake_tick += pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS);
  (void)osDelayUntil(s_control_wake_tick);
}

/*
 * 功能：读取 controlTask 实际循环次数
 * 输入：无
 * 输出：运行计数（32 位，displayTask 用差值计算频率）
 */
uint32_t ControlTask_GetRunCount(void)
{
  return s_control_run_count;
}

/*
 * 功能：获取最近一次 controlTask 采集的前 8 路传感器原始电平
 * 输入：无
 * 输出：指向 8 字节数组的只读指针，下标 0..7 对应 x1..x8
 */
const uint8_t *ControlTask_GetFrontSensorLevels(void)
{
  return s_front_sensor_levels;
}

/*
 * 功能：获取最近一次 controlTask 采集的后 8 路传感器原始电平
 * 输入：无
 * 输出：指向 8 字节数组的只读指针，下标 0..7 对应 x1..x8
 */
const uint8_t *ControlTask_GetBackSensorLevels(void)
{
  return s_back_sensor_levels;
}

/*
 * 功能：获取前 8 路巡线位掩码
 * 输入：无
 * 输出：bit0 = x1 ... bit7 = x8；1 表示检测到线
 */
uint8_t ControlTask_GetFrontLineMask(void)
{
  return s_front_line_mask;
}

/*
 * 功能：获取后 8 路巡线位掩码
 * 输入：无
 * 输出：bit0 = x1 ... bit7 = x8；1 表示检测到线
 */
uint8_t ControlTask_GetBackLineMask(void)
{
  return s_back_line_mask;
}

/*
 * 功能：读取状态机 3 最近一次 F1~F8 检测掩码
 * 输入：无
 * 输出：bit0 = F1 ... bit7 = F8；1 表示检测到黑线
 */
uint8_t ControlTask_GetRunLastFrontMask(void)
{
  return s_run_last_front_mask;
}

/*
 * 功能：读取状态机 3 触发原地停车时的 F1~F8 掩码
 * 输入：无
 * 输出：触发掩码；0 = 尚未触发
 */
uint8_t ControlTask_GetRunBlackMask(void)
{
  return s_run_black_mask;
}

/*
 * 功能：读取状态机 3 触发停车瞬间保存的 F1~F8 原始电平
 * 输入：无
 * 输出：指向 8 字节数组的只读指针，下标 0..7 = F1..F8
 */
const uint8_t *ControlTask_GetRunTriggerLevels(void)
{
  return s_run_trigger_levels;
}

/*
 * Function: 3 s stand check (requirement 1). Called every control period.
 */
static void ControlTask_UpdateStandCheck(void)
{
  float    x;
  float    d;
  uint32_t now;

  if (s_stand_active == 0U)
  {
    return;
  }

  x = Encoder_GetPosition();
  d = fabsf(x - s_stand_x0_m);
  if (d > s_stand_max_dev_m)
  {
    s_stand_max_dev_m = d;
  }

  now = HAL_GetTick();
  if ((now - s_stand_t0_ms) >= CONTROL_STAND_WINDOW_MS)
  {
    s_stand_active  = 0U;
    s_stand_dev_cm  = s_stand_max_dev_m * 100.0f;
    s_stand_result  = (s_stand_max_dev_m <= CONTROL_STAND_MAX_DEV_M) ? 1U : 2U;
    s_run_armed     = (s_stand_result == 1U) ? 1U : 0U;
    ControlTask_BuzzerBeepOneSecond();
  }
}
/************************ (C) COPYRIGHT *****END OF FILE***********************/
