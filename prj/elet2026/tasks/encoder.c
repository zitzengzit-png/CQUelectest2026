/**
  ******************************************************************************
  * @file    encoder.c
  * @brief   TIM3/TIM4 正交编码器读取：共模位置/速度送 PID 任务。
  ******************************************************************************
  */

/* 头文件包含 ----------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "dwt_time.h"
#include "cmsis_os.h"
#include "encoder.h"

/* 私有变量 ------------------------------------------------------------------*/
static uint16_t s_last_left  = ENCODER_INIT_COUNT;
static uint16_t s_last_right = ENCODER_INIT_COUNT;
static int32_t  s_left_total  = 0;
static int32_t  s_right_total = 0;
static uint8_t  s_encoder_initialized = 0U;

/* 1 kHz 采样：20 ms 滑动窗（20 个 1 ms 块，增量维护和，O(1)） */
static int32_t  s_ring[ENCODER_SPD_RING];
static uint32_t s_ring_cyc[ENCODER_SPD_RING];
static uint32_t s_ring_idx = 0U;
static int32_t  s_sum_ring = 0;

/* M/T（T 法）：计数触发累计，有符号，可处理反向 */
static int32_t  s_mt_sum   = 0;
static uint32_t s_mt_start = 0U;

/* 输出缓存 */
static float   s_pos_cache = 0.0f;
static float   s_spd_cache = 0.0f;
static float   s_spd_slide = 0.0f;
static uint8_t s_first_tick = 1U;
static uint8_t s_use_m      = 0U;   /* 1 = 当前使用 M 法（固定时间窗） */

/* ENCODER_MT_* / ENCODER_SPD_RING 来自 robot_config.h */

/* ========================================================================== */
/*                              以下为函数实现                                */
/* ========================================================================== */

/*
 * 功能：设置 TIM3/TIM4 初始 CNT 并启动编码器接口
 * 输入：无
 * 输出：1 = 两路都启动成功；0 = 启动失败
 */
uint8_t Encoder_Init(void)
{
  uint8_t i;

  s_encoder_initialized = 0U;
  s_left_total  = 0;
  s_right_total = 0;
  s_last_left   = ENCODER_INIT_COUNT;
  s_last_right  = ENCODER_INIT_COUNT;

  s_ring_idx   = 0U;
  s_sum_ring   = 0;
  s_mt_sum     = 0;
  s_mt_start   = 0U;
  s_pos_cache  = 0.0f;
  s_spd_cache  = 0.0f;
  s_spd_slide  = 0.0f;
  s_first_tick = 1U;
  s_use_m      = 0U;
  for (i = 0U; i < ENCODER_SPD_RING; i++)
  {
    s_ring[i]     = 0;
    s_ring_cyc[i] = 0U;
  }

  if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK)
  {
    return 0U;
  }

  if (HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK)
  {
    return 0U;
  }

  /*
   * 16 位总计数 65536，初始值取 1/10（6554）。
   * 软件只用 int16_t 差值累计，所以该值只影响回绕余量，不影响方向判断。
   */
  __HAL_TIM_SET_COUNTER(&htim3, ENCODER_INIT_COUNT);
  __HAL_TIM_SET_COUNTER(&htim4, ENCODER_INIT_COUNT);
  s_last_left = ENCODER_INIT_COUNT;
  s_last_right = ENCODER_INIT_COUNT;

  s_encoder_initialized = 1U;

  return 1U;
}

/*
 * 功能：读取左右编码器增量，累计共模位置/速度并转换为米、米/秒
 * 输入：position_m —— 输出共模位置（m）；
 *       speed_mps —— 输出共模速度（m/s）
 * 输出：无
 *
 * 说明：
 *   - 右编码器 TIM3 = PA6/PA7；
 *   - 左编码器 TIM4 = PD12/PD13；
 *   - int16_t 差值自动处理 16 位 CNT 的 0/65535 回绕；
 *   - 共模位置/速度取左右平均；
 *   - 原始计数 × ENCODER_METERS_PER_COUNT 转为米；
 *   - 输出不做任何滤波：速度阶跃超调对滤波极其敏感（8 Hz 差 21.7%），
 *     且这个通道的滤波收益很小（见 matlab/SIMULATION.md §8.8 的评估）。
 */
void Encoder_Tick1kHz(uint32_t now_cycles)
{
  uint16_t now_left;
  uint16_t now_right;
  int16_t  delta_left;
  int16_t  delta_right;
  int32_t  d_left;
  int32_t  d_right;
  int32_t  d_common;
  uint32_t span_cyc;
  float    dt_s;
  uint8_t  i;

  if (s_encoder_initialized == 0U)
  {
    return;
  }

  /* 读两个 16 位计数器（单次读，原子；int16 差值自动处理回绕） */
  now_left  = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);   /* 左 = TIM4 */
  now_right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);   /* 右 = TIM3 */

  delta_left  = (int16_t)(now_left  - s_last_left);
  delta_right = (int16_t)(now_right - s_last_right);
  s_last_left  = now_left;
  s_last_right = now_right;

  d_left  = (int32_t)delta_left  * (int32_t)ENCODER_LEFT_SIGN;
  d_right = (int32_t)delta_right * (int32_t)ENCODER_RIGHT_SIGN;

  s_left_total  += d_left;
  s_right_total += d_right;

  d_common = d_left + d_right;   /* 共模增量（未除 2） */

  /* 位置：0.155 mm/计数，与任何窗口都无关 */
  s_pos_cache = ((float)s_left_total + (float)s_right_total)
                * 0.5f * ENCODER_METERS_PER_COUNT;

  /* 首拍：把环形缓冲的时间戳填成"当前时刻"，避免算出巨大的跨度 */
  if (s_first_tick != 0U)
  {
    for (i = 0U; i < ENCODER_SPD_RING; i++)
    {
      s_ring[i]     = 0;
      s_ring_cyc[i] = now_cycles;
    }
    s_ring_idx   = 0U;
    s_sum_ring   = 0;
    s_mt_sum     = 0;
    s_mt_start   = now_cycles;
    s_first_tick = 0U;
  }

  /* 20 ms 滑动窗（M 法）：先减最老、再加最新 */
  s_sum_ring += d_common - s_ring[s_ring_idx];
  s_ring[s_ring_idx]     = d_common;
  s_ring_cyc[s_ring_idx] = now_cycles;
  s_ring_idx = (uint32_t)((s_ring_idx + 1U) % ENCODER_SPD_RING);

  span_cyc = now_cycles - s_ring_cyc[s_ring_idx];
  if (span_cyc > 0U)
  {
    dt_s = (float)span_cyc / (float)SystemCoreClock;
    if (dt_s > 0.0f)
    {
      s_spd_slide = (float)s_sum_ring * 0.5f * ENCODER_METERS_PER_COUNT / dt_s;
    }
  }

  /* M/T 切换（滞回）：高速用 M 法，低速用 T 法 */
  if (s_use_m != 0U)
  {
    if (s_spd_slide < ENCODER_MT_SWITCH_DOWN_MPS)
    {
      s_use_m    = 0U;
      s_mt_sum   = 0;
      s_mt_start = now_cycles;
    }
  }
  else
  {
    if (s_spd_slide > ENCODER_MT_SWITCH_UP_MPS)
    {
      s_use_m    = 1U;
      s_mt_sum   = 0;
      s_mt_start = now_cycles;
    }
  }

  if (s_use_m != 0U)
  {
    /* M 法：固定 20 ms 滑动窗 */
    s_spd_cache = s_spd_slide;
  }
  else
  {
    /* T 法：累计满 N 个计数再出一次结果（时间用 DWT 实测） */
    s_mt_sum += d_common;

    if ((s_mt_sum >= (int32_t)ENCODER_MT_MIN_COUNTS) ||
        (s_mt_sum <= -(int32_t)ENCODER_MT_MIN_COUNTS))
    {
      dt_s = (float)(now_cycles - s_mt_start) / (float)SystemCoreClock;
      if (dt_s > 0.0f)
      {
        s_spd_cache = (float)s_mt_sum * 0.5f * ENCODER_METERS_PER_COUNT / dt_s;
      }
      s_mt_sum   = 0;
      s_mt_start = now_cycles;
    }
    else if ((now_cycles - s_mt_start) >
             (uint32_t)(ENCODER_MT_TIMEOUT_MS * (SystemCoreClock / 1000U)))
    {
      /* 长时间不足 N 个计数 → 判静止 */
      s_spd_cache = 0.0f;
      s_mt_sum    = 0;
      s_mt_start  = now_cycles;
    }
    else
    {
      /* 窗口中：保持上一次的值 */
    }
  }
}

/*
 * 功能：读取 1 kHz 采样得到的共模位置与速度（只读缓存，不读硬件）
 * 输入：position_m —— 输出共模位置（m）；speed_mps —— 输出共模速度（m/s）
 * 输出：无
 * 说明：真正的计数器读取在 Encoder_Tick1kHz() 里，本函数只为兼容旧调用点保留。
 */
void Encoder_Update(float *position_m, float *speed_mps)
{
  if (position_m != NULL)
  {
    *position_m = s_pos_cache;
  }

  if (speed_mps != NULL)
  {
    *speed_mps = s_spd_cache;
  }
}

/*
 * 功能：取 1 kHz 采样得到的共模位置
 * 输入：无
 * 输出：共模位置（m），分辨率 0.155 mm/计数
 */
float Encoder_GetPosition(void)
{
  return s_pos_cache;
}

/*
 * 功能：取 1 kHz 采样得到的共模速度（M/T 法：高速固定时间窗 / 低速计数触发）
 * 输入：无
 * 输出：共模速度（m/s）
 */
float Encoder_GetSpeed(void)
{
  return s_spd_cache;
}

/*
 * 功能：只读共模位置（不消费计数、不产生速度样本）
 * 输入：position_m —— 输出共模位置（m）
 * 输出：无
 *
 * 说明：把“自上次 Encoder_Update() 以来还没被消费的增量”也算进位置，
 *       但不更新 s_last_left/s_last_right、s_left_total/s_right_total、
 *       s_last_cycles、s_last_update_tick —— 这些留给下一次 Encoder_Update()，
 *       速度窗口因此不会被破坏。
 */
void Encoder_PeekCommonPosition(float *position_m)
{
  if (position_m == NULL)
  {
    return;
  }

  /* 1 kHz 采样已经维护好位置缓存，这里直接返回，不再读硬件 */
  *position_m = s_pos_cache;
}

/*
 * 功能：读取左编码器累计脉冲（调试用）
 * 输入：无
 * 输出：左累计脉冲
 */
int32_t Encoder_GetLeftTotal(void)
{
  return s_left_total;
}

/*
 * 功能：读取右编码器累计脉冲（调试用）
 * 输入：无
 * 输出：右累计脉冲
 */
int32_t Encoder_GetRightTotal(void)
{
  return s_right_total;
}

/************************ (C) COPYRIGHT *****END OF FILE***********************/
