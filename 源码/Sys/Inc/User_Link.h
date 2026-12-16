/**
  ******************************************************************************
  * @file    User_Link.h
  * @brief   与 Jetson 的串口报文协议（仿 CAN：按 ID 区分报文，带序号和 CRC）。
  *          协议定义见上位机目录 7.其他工具/驭介串口采集/PROTOCOL.md。
  ******************************************************************************
  */
#ifndef __USER_LINK_H__
#define __USER_LINK_H__
#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 启动 USART1 接收。由调度器在创建发送任务前调用一次。 */
void User_Link_Init(void);

/* 每 10 ms 调用一次：处理收到的报文，并发送本周期的状态报文。 */
void User_Link_Task(uint16_t dT_ms);

#ifdef __cplusplus
}
#endif
#endif /* __USER_LINK_H__ */
