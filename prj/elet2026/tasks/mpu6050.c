/**
  ******************************************************************************
  * @file    mpu6050.c
  * @brief   MPU6050 驱动实现：I2C1 + DMA 读 6 字节陀螺，DRDY 触发。
  ******************************************************************************
  * @note    所有可调参数见 robot_config.h 的「MPU6050 快路角速度」段。
  ******************************************************************************
  */

/* 头文件包含 ----------------------------------------------------------------*/
#include <math.h>
#include "mpu6050.h"
#include "main.h"
#include "i2c.h"
#include "dwt_time.h"
#include "cmsis_os.h"

/* FASTIMUDONE 由 freertos.c 创建（计数信号量） */
extern osSemaphoreId_t FASTIMUDONEBinarySemHandle;

/* MPU6050 寄存器地址 --------------------------------------------------------*/
#define MPU_RA_SMPLRT_DIV         0x19U
#define MPU_RA_CONFIG             0x1AU
#define MPU_RA_GYRO_CONFIG        0x1BU
#define MPU_RA_INT_PIN_CFG        0x37U
#define MPU_RA_INT_ENABLE         0x38U
#define MPU_RA_GYRO_XOUT_H        0x43U
#define MPU_RA_PWR_MGMT_1         0x6BU
#define MPU_RA_WHO_AM_I           0x75U

#define MPU_WHO_AM_I_VALUE        0x68U
#define MPU_GYRO_BYTES            6U

/* 私有变量 ------------------------------------------------------------------*/
static uint8_t s_gyro_buf[MPU_GYRO_BYTES];    /* DMA 目标缓冲 */

static volatile float    s_pitch_rate_dps;
static volatile uint32_t s_ts_cycles;
static volatile uint32_t s_frame_cnt;
static volatile uint32_t s_busy_cnt;
static volatile uint32_t s_err_cnt;
static volatile uint32_t s_overrun_cnt;

static uint8_t s_who_am_i;
static uint8_t s_ready;

/* 私有函数声明 --------------------------------------------------------------*/
static uint8_t MPU_WriteReg(uint8_t reg, uint8_t value);
static uint8_t MPU_ReadReg(uint8_t reg, uint8_t *value);

/* ========================================================================== */
/*                                 寄存器读写                                  */
/* ========================================================================== */

/*
 * 功能：写一个寄存器（阻塞，仅初始化用）
 * 输入：reg —— 寄存器地址；value —— 写入值
 * 输出：1 = 成功；0 = 失败
 */
static uint8_t MPU_WriteReg(uint8_t reg, uint8_t value)
{
  if (HAL_I2C_Mem_Write(&hi2c1, MPU6050_I2C_ADDR, reg,
                        I2C_MEMADD_SIZE_8BIT, &value, 1U,
                        MPU6050_I2C_TIMEOUT_MS) != HAL_OK)
  {
    return 0U;
  }
  return 1U;
}

/*
 * 功能：读一个寄存器（阻塞，仅初始化/自检用）
 * 输入：reg —— 寄存器地址；value —— 输出值
 * 输出：1 = 成功；0 = 失败
 */
static uint8_t MPU_ReadReg(uint8_t reg, uint8_t *value)
{
  if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_I2C_ADDR, reg,
                       I2C_MEMADD_SIZE_8BIT, value, 1U,
                       MPU6050_I2C_TIMEOUT_MS) != HAL_OK)
  {
    return 0U;
  }
  return 1U;
}

/* ========================================================================== */
/*                                   初始化                                    */
/* ========================================================================== */

uint8_t MPU6050_Init(void)
{
  uint8_t id = 0U;

  s_ready          = 0U;
  s_frame_cnt      = 0U;
  s_busy_cnt       = 0U;
  s_err_cnt        = 0U;
  s_overrun_cnt    = 0U;
  s_pitch_rate_dps = 0.0f;
  s_ts_cycles      = 0U;

  /* 上电稳定 */
  HAL_Delay(50U);

  /* 1) 复位（DEVICE_RESET） */
  if (MPU_WriteReg(MPU_RA_PWR_MGMT_1, 0x80U) == 0U)
  {
    return 0U;
  }
  HAL_Delay(100U);

  /* 2) 唤醒：清 SLEEP，时钟源 = PLL(X 陀螺) */
  if (MPU_WriteReg(MPU_RA_PWR_MGMT_1, 0x01U) == 0U)
  {
    return 0U;
  }
  HAL_Delay(10U);

  /* 3) 采样率分频 = 0：ODR 由 DLPF 决定（DLPF 开 → 1 kHz） */
  if (MPU_WriteReg(MPU_RA_SMPLRT_DIV, 0x00U) == 0U)
  {
    return 0U;
  }

  /* 4) 数字低通滤波：DLPF_CFG 位于 CONFIG 的 bit2..4 */
  if (MPU_WriteReg(MPU_RA_CONFIG,
                   (uint8_t)((MPU6050_DLPF_CFG & 0x07U) << 2)) == 0U)
  {
    return 0U;
  }

  /* 5) 陀螺量程 ±250 dps（FS_SEL = 0） */
  if (MPU_WriteReg(MPU_RA_GYRO_CONFIG, 0x00U) == 0U)
  {
    return 0U;
  }

  /* 6) INT 引脚：推挽 + 高有效 + 锁存 + 任意读清 */
  if (MPU_WriteReg(MPU_RA_INT_PIN_CFG, MPU6050_INT_PIN_CFG_VALUE) == 0U)
  {
    return 0U;
  }

  /* 7) 使能 DATA_RDY 中断（bit0） */
  if (MPU_WriteReg(MPU_RA_INT_ENABLE, 0x01U) == 0U)
  {
    return 0U;
  }

  /* 8) 自检：读 WHO_AM_I */
  if (MPU_ReadReg(MPU_RA_WHO_AM_I, &id) == 0U)
  {
    return 0U;
  }
  s_who_am_i = id;
  if (id != MPU_WHO_AM_I_VALUE)
  {
    return 0U;
  }

  s_ready = 1U;
  return 1U;
}

/* ========================================================================== */
/*                              数据通路（DMA）                                */
/* ========================================================================== */

uint8_t MPU6050_StartRead(void)
{
  if (s_ready == 0U)
  {
    return 0U;
  }

  /* 上一帧未完成：丢弃本次（DRDY 周期性到来，下一帧自然补上） */
  if (HAL_I2C_Mem_Read_DMA(&hi2c1, MPU6050_I2C_ADDR, MPU_RA_GYRO_XOUT_H,
                           I2C_MEMADD_SIZE_8BIT, s_gyro_buf,
                           MPU_GYRO_BYTES) != HAL_OK)
  {
    s_busy_cnt++;
    return 0U;
  }

  return 1U;
}

/*
 * 功能：I2C1 DMA 读完成回调（覆写 HAL 弱函数）
 * 输入：hi2c —— I2C 句柄
 * 输出：无
 * 说明：ISR 上下文。只做整数换算 + 时间戳 + 释放信号量，不做浮点以外的工作。
 */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  int16_t g[3];
  float   raw;
  uint8_t axis;

  if ((hi2c == NULL) || (hi2c->Instance != I2C1))
  {
    return;
  }

  g[0] = (int16_t)(((uint16_t)s_gyro_buf[0] << 8) | (uint16_t)s_gyro_buf[1]);
  g[1] = (int16_t)(((uint16_t)s_gyro_buf[2] << 8) | (uint16_t)s_gyro_buf[3]);
  g[2] = (int16_t)(((uint16_t)s_gyro_buf[4] << 8) | (uint16_t)s_gyro_buf[5]);

  /* 轴选择由 MPU6050_PITCH_AXIS 决定（0=Gx, 1=Gy, 2=Gz），越界按 Gx 处理 */
  axis = (uint8_t)(((MPU6050_PITCH_AXIS >= 0) && (MPU6050_PITCH_AXIS <= 2))
                   ? MPU6050_PITCH_AXIS : 0);
  raw = (float)g[axis];

  s_pitch_rate_dps = ((raw / MPU6050_GYRO_LSB_PER_DPS) + MPU6050_GYRO_BIAS_DPS)
                     * MPU6050_PITCH_RATE_SIGN;
  s_ts_cycles = DWTTime_GetCycles();
  s_frame_cnt++;

  if (FASTIMUDONEBinarySemHandle != NULL)
  {
    if (osSemaphoreRelease(FASTIMUDONEBinarySemHandle) != osOK)
    {
      s_overrun_cnt++;   /* 信号量已满：PID 没跟上 */
    }
  }
}

/*
 * 功能：I2C 错误回调转发入口（由 oled.c 的 HAL_I2C_ErrorCallback 调用）
 * 输入：无
 * 输出：无
 */
void MPU6050_OnI2CError(void)
{
  s_err_cnt++;
}

/* ========================================================================== */
/*                                  取值接口                                   */
/* ========================================================================== */

float MPU6050_GetPitchRateDps(void)
{
  return s_pitch_rate_dps;
}

uint32_t MPU6050_GetTimestampCycles(void)
{
  return s_ts_cycles;
}

uint32_t MPU6050_GetFrameCount(void)
{
  return s_frame_cnt;
}

uint8_t MPU6050_IsReady(void)
{
  return s_ready;
}

void MPU6050_GetStats(MPU6050_Stats_t *stats)
{
  if (stats == NULL)
  {
    return;
  }

  stats->frame_cnt   = s_frame_cnt;
  stats->busy_cnt    = s_busy_cnt;
  stats->err_cnt     = s_err_cnt;
  stats->overrun_cnt = s_overrun_cnt;
  stats->who_am_i    = s_who_am_i;
  stats->ready       = s_ready;
}

void MPU6050_ResetStats(void)
{
  s_frame_cnt   = 0U;
  s_busy_cnt    = 0U;
  s_err_cnt     = 0U;
  s_overrun_cnt = 0U;
}

/************************ (C) COPYRIGHT *****END OF FILE***********************/

