/**
  ******************************************************************************
  * @file    Vofa_Info.h
  * @brief   VOFA调试信息输出头文件。
  *          
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 DRVEXO.
  * All rights reserved.
  *
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __VOFA_INFO_H__
#define __VOFA_INFO_H__
#ifdef __cplusplus
extern "C" {
#endif
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "HipExoApp.h"

/* Private defines -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/* Exported extern variables -------------------------------------------------*/

/* Exported functions prototypes ---------------------------------------------*/
/* 周期发送控制、启停和挡位调试数据；当前布局共 75 个通道（66 起为帧计数器和 IMU 六轴）。 */
void Vofa_Info_Task(uint16_t dT_ms);
/* 按当前模式把快照填入 0–65 号通道（不含 66 起的计数器和 IMU），供报文协议的诊断页复用。 */
void Vofa_Info_Fill(const HipExoControl_DebugSnapshot *debug, float *ch);

#ifdef __cplusplus
}
#endif
#endif   /* __VOFA_INFO_H__ */
