/**
  ******************************************************************************
  * @file    mpu6050.h
  * @brief   MPU6050 六轴 IMU 驱动（快路角速度，1 kHz）。
  ******************************************************************************
  * @note    数据流：
  *          MPU6050 DRDY(PA15) EXTI
  *            -> MPU6050_StartRead()  启动 I2C1 的 6 字节 DMA 读
  *            -> HAL_I2C_MemRxCpltCallback()  换算 deg/s + 记 DWT 时间戳
  *            -> osSemaphoreRelease(FASTIMUDONEBinarySem)
  *            -> PID 任务以 1 kHz 节拍运行
  *
  *          本模块只提供"角速度"，不提供角度：
  *          角度由 ATK-MS901M 的融合结果提供（250 Hz），再由 PID 任务外推。
  *
  *          参数（地址/轴/量程/DLPF/信号量上限）均在 robot_config.h。
  ******************************************************************************
  */

#ifndef __MPU6050_H
#define __MPU6050_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "robot_config.h"

/* 驱动统计量（调试/遥测用） */
typedef struct
{
  uint32_t frame_cnt;    /* 成功完成的采样帧数 */
  uint32_t busy_cnt;     /* 上一帧 DMA 未完成就又来 DRDY，被丢弃的次数 */
  uint32_t err_cnt;      /* I2C 错误次数 */
  uint32_t overrun_cnt;  /* FASTIMUDONE 已满、本次 release 失败次数 */
  uint8_t  who_am_i;     /* 上电自检读到的 WHO_AM_I（应 0x68） */
  uint8_t  ready;        /* 1 = 初始化成功 */
} MPU6050_Stats_t;

/*
 * 功能：初始化 MPU6050（复位 → 唤醒 → 1 kHz ODR + DLPF + INT 配置 → 自检）
 * 输入：无
 * 输出：1 = 成功；0 = 失败（I2C 无应答或 WHO_AM_I 不符）
 * 说明：阻塞式 I2C，仅在初始化阶段调用；内部含约 120 ms 延时。
 */
uint8_t MPU6050_Init(void);

/*
 * 功能：启动一次 6 字节陀螺 DMA 读（供 EXTI 中断调用）
 * 输入：无
 * 输出：1 = 已启动；0 = 忙/失败（计入 busy_cnt 或 err_cnt）
 * 说明：ISR 内调用，内部只调用 HAL_I2C_Mem_Read_DMA()，不阻塞。
 */
uint8_t MPU6050_StartRead(void);

/*
 * 功能：取最近一帧的 pitch 角速度
 * 输入：无
 * 输出：deg/s（已按 MPU6050_PITCH_AXIS / MPU6050_PITCH_RATE_SIGN 处理）
 */
float MPU6050_GetPitchRateDps(void);

/*
 * 功能：取最近一帧的采样时刻
 * 输入：无
 * 输出：DWT CYCCNT（168 MHz，32 位，约 25.6 s 回绕）
 */
uint32_t MPU6050_GetTimestampCycles(void);

/*
 * 功能：取累计成功帧数（用于测频率/判活）
 * 输入：无
 * 输出：帧计数
 */
uint32_t MPU6050_GetFrameCount(void);

/*
 * 功能：查询驱动是否已初始化成功
 * 输入：无
 * 输出：1 = 就绪；0 = 未就绪（I2C 无应答 / WHO_AM_I 不符 / 未初始化）
 * 说明：未就绪期间 displayTask 在 OLED 上显示 "MPU:ERR"
 */
uint8_t MPU6050_IsReady(void);

/*
 * 功能：读取全部统计量
 * 输入：stats —— 输出结构体
 * 输出：无
 */
void MPU6050_GetStats(MPU6050_Stats_t *stats);

/*
 * 功能：清零统计量（不影响数据）
 * 输入：无
 * 输出：无
 */
void MPU6050_ResetStats(void);

/*
 * 功能：I2C1 错误回调入口（由 oled.c 的 HAL_I2C_ErrorCallback 转发）
 * 输入：无
 * 输出：无
 */
void MPU6050_OnI2CError(void);

#ifdef __cplusplus
}
#endif

#endif /* __MPU6050_H */

/************************ (C) COPYRIGHT *****END OF FILE***********************/
