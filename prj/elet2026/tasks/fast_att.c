/**
  ******************************************************************************
  * @file    fast_att.c
  * @brief   快路姿态外推器实现（predict-reset）。
  ******************************************************************************
  * @note    θ ← θ_MS（锚点，已补偿 MS 延迟）
  *          每 1 ms：θ ← θ + ω·dt
  *          下一帧 MS：θ ← θ_pred + clamp(θ_MS − θ_pred, ±JUMP_MAX)
  *          超过 MS_LOST_MS 无新帧：停止积分（冻结在最后值，避免纯积分漂移）
  ******************************************************************************
  */

/* 头文件包含 ----------------------------------------------------------------*/
#include <math.h>
#include "main.h"
#include "fast_att.h"

/* 私有变量 ------------------------------------------------------------------*/
static float    s_pitch = 0.0f;     /* 当前外推角度（deg） */
static float    s_rate  = 0.0f;     /* 最近一次角速度（deg/s） */
static uint32_t s_last_cyc = 0U;    /* 最近一次积分/锚点时刻（DWT） */
static uint32_t s_ms_cyc   = 0U;    /* 最近一帧 MS 的时刻（DWT） */
static uint32_t s_ms_age  = 0U;     /* 距上一帧 MS 的累计周期数 */
static uint8_t  s_started = 0U;     /* 是否已收到过 MS 帧 */
static uint8_t  s_alive   = 0U;     /* MS 帧是否新鲜 */

#define FASTATT_CYC_PER_MS   (SystemCoreClock / 1000U)

/* ========================================================================== */
/*                              以下为函数实现                                */
/* ========================================================================== */

void FastAtt_Init(void)
{
  s_pitch   = 0.0f;
  s_rate    = 0.0f;
  s_last_cyc = 0U;
  s_ms_cyc   = 0U;
  s_ms_age   = 0U;
  s_started  = 0U;
  s_alive    = 0U;
}

void FastAtt_OnMsFrame(float pitch_deg, uint32_t ts_cycles)
{
  float   predicted;
  float   diff;
  float   dt_s;
  uint32_t dcyc;

  if (s_started == 0U)
  {
    /* 第一帧：直接锚定，不做门控 */
    s_pitch    = pitch_deg;
    s_last_cyc = ts_cycles;
    s_ms_cyc   = ts_cycles;
    s_ms_age   = 0U;
    s_started  = 1U;
    s_alive    = 1U;
    return;
  }

  /* 把当前估计推进到该帧时刻，得到"预测值" */
  dcyc = ts_cycles - s_last_cyc;
  dt_s = (float)dcyc / (float)SystemCoreClock;
  if (dt_s > FASTATT_DT_MAX_S)
  {
    dt_s = FASTATT_DT_MAX_S;
  }
  predicted = s_pitch + s_rate * dt_s;

  /* 门控：差异过大说明 MS 跳变（磁干扰/融合重置），限幅回拉而不是硬跳 */
  diff = pitch_deg - predicted;
  if (diff > FASTATT_JUMP_MAX_DEG)
  {
    diff = FASTATT_JUMP_MAX_DEG;
  }
  else if (diff < -FASTATT_JUMP_MAX_DEG)
  {
    diff = -FASTATT_JUMP_MAX_DEG;
  }

  s_pitch    = predicted + diff;
  s_last_cyc = ts_cycles;
  s_ms_cyc   = ts_cycles;
  s_ms_age   = 0U;
  s_started  = 1U;
  s_alive    = 1U;
}

void FastAtt_OnGyro(float rate_dps, uint32_t now_cycles)
{
  float    dt_s;
  uint32_t dcyc;

  s_rate = rate_dps;

  if (s_started == 0U)
  {
    s_last_cyc = now_cycles;
    return;
  }

  dcyc = now_cycles - s_last_cyc;
  s_last_cyc = now_cycles;

  dt_s = (float)dcyc / (float)SystemCoreClock;
  if (dt_s > FASTATT_DT_MAX_S)
  {
    dt_s = FASTATT_DT_MAX_S;   /* 防任务停顿后的巨大跳变 */
  }

  /* 掉帧降级：太久没有 MS 锚点就不再积分，避免纯积分漂移 */
  s_ms_age += dcyc;
  if (s_ms_age > ((uint32_t)FASTATT_MS_LOST_MS * FASTATT_CYC_PER_MS))
  {
    s_alive = 0U;
    return;
  }

  s_alive = 1U;
  s_pitch += rate_dps * dt_s;
}

float FastAtt_GetPitch(void)
{
  return s_pitch;
}

uint8_t FastAtt_IsAlive(void)
{
  return s_alive;
}

/************************ (C) COPYRIGHT *****END OF FILE***********************/
