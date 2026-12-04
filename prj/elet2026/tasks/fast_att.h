/**
  ******************************************************************************
  * @file    fast_att.h
  * @brief   快路姿态外推器（predict-reset）：MS 角度锚点 + MPU 角速度积分。
  ******************************************************************************
  * @note    用途：把 250 Hz 的 MS901M 融合角度，用 1 kHz 的 MPU6050 角速度
  *          外推到"当前时刻"，消除 MS 帧的零阶保持延迟（0~4 ms）。
  *
  *          误差预算（4 ms 窗口）：
  *            零偏 0.5 dps      → 0.002°
  *            标度 ±1% @200dps  → 0.008°
  *            噪声 0.04 dps     → 0.003°
  *          合计 ≈0.01°，远小于 MS 自身噪声（0.05~0.1°），
  *          因此**不需要卡尔曼滤波**，直接"预测-重置"即可。
  *
  *          三条保护：
  *            1) 跳变门控：单帧修正量超过 FASTATT_JUMP_MAX_DEG 时限幅回拉；
  *            2) 掉帧降级：超过 FASTATT_MS_LOST_MS 没有 MS 帧则停止积分（防漂移）；
  *            3) dt 上限：单步积分 dt 不超过 FASTATT_DT_MAX_S。
  *
  *          参数见 robot_config.h 的「快路姿态外推」段。
  ******************************************************************************
  */

#ifndef __FAST_ATT_H
#define __FAST_ATT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "robot_config.h"

/*
 * 功能：初始化/复位外推器（角度、时间戳、掉帧标志全部清零）
 * 输入：无
 * 输出：无
 */
void FastAtt_Init(void);

/*
 * 功能：收到一帧新的 MS 角度时调用——作为新锚点
 * 输入：pitch_deg —— 已补偿 MS 链路延迟的 pitch（deg）
 *       ts_cycles —— 该帧对应的 DWT CYCCNT
 * 输出：无
 * 说明：差值超过 FASTATT_JUMP_MAX_DEG 时按限幅回拉，不硬跳。
 */
void FastAtt_OnMsFrame(float pitch_deg, uint32_t ts_cycles);

/*
 * 功能：每个 1 kHz 拍调用——用角速度把角度积分到当前时刻
 * 输入：rate_dps  —— MPU 的 pitch 角速度（deg/s）
 *       now_cycles —— 当前 DWT CYCCNT
 * 输出：无
 */
void FastAtt_OnGyro(float rate_dps, uint32_t now_cycles);

/*
 * 功能：取当前外推结果
 * 输入：无
 * 输出：pitch（deg）；尚未收到任何 MS 帧时返回 0
 */
float FastAtt_GetPitch(void);

/*
 * 功能：查询是否仍在使用外推（1 = MS 帧新鲜；0 = 掉帧已降级）
 * 输入：无
 * 输出：1/0
 */
uint8_t FastAtt_IsAlive(void);

#ifdef __cplusplus
}
#endif

#endif /* __FAST_ATT_H */

/************************ (C) COPYRIGHT *****END OF FILE***********************/
