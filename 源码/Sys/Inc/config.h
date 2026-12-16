/**
  ******************************************************************************
  * @file    config.h
  * @brief   配置头文件。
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
#ifndef __CONFIG_H__
#define __CONFIG_H__
#ifdef __cplusplus
extern "C" {
#endif
/* Includes ------------------------------------------------------------------*/
#include "main.h"
/* Private defines -----------------------------------------------------------*/

#define VOFA_INFO       1U
#define USER_LINK_PROTOCOL 1U   /* USART1 输出格式：1 为 Jetson 报文协议（PROTOCOL.md），0 为 VOFA+ JustFloat 75 通道 */
#define USRCONFIG_CLEAR_MAGIC_FLAG   0U
#define LOWPOWER_FLAG_DEBUG          0U
#define TEST_IN                      0U     //跳过检测
#define APP_VERSION_0         0
#define APP_VERSION_1         1
#define APP_VERSION_2         7

#define USRCONFIG_START_ADDR      0x080FE000U
#define USRCONFIG_SIZE            0x2000U
#define USRCONFIG_BANK            FLASH_BANK_2
#define USRCONFIG_SECTOR          FLASH_SECTOR_63
#define MAGIC_FLAG                0xD0D0D0D0U

/* Exported types ------------------------------------------------------------*/
struct Usr_Config_t{
    uint8_t brightness;           //灯光亮度
    uint8_t volume;               //音量
    uint8_t motor_cali_flag;      //电机校准标志位
    uint32_t magic_flag;          //魔法标志位
    uint64_t SN_SN;               //SN
    uint8_t fan_check_result;     //风扇检测
    uint8_t speaker_check_result; //喇叭检测
    uint8_t key_rgb_check_result; //按键和RGB检测
    uint8_t active_result;        //上线标志位
    uint8_t reserved_test_result; //保留原整机检测结果字节，兼容旧版Flash数据
    uint8_t left_motor_direction; //左电机方向
    uint8_t right_motor_direction;//右电机方向

    uint8_t reserved[14];        //保留原配置布局，兼容旧版Flash数据
    uint8_t smooth_assist_flag;   //平缓助力开关：0关闭，1打开
    uint8_t temperature_mode;     //温度模式：0极致冷却，1均衡温度，2狂暴模式
    uint8_t low_speed_mode_flag;  //低速模式：0关闭，1打开
    uint32_t version;                //主控APP版本
};
/* Exported extern variables -------------------------------------------------*/
extern struct Usr_Config_t Usr_Config;

/* Exported functions prototypes ---------------------------------------------*/
void Sys_UsrConfig_SetDefault(void);
int32_t Sys_UsrConfig_Read(struct Usr_Config_t *config);
int32_t Sys_UsrConfig_Erase(void);
int32_t Sys_UsrConfig_Write(const struct Usr_Config_t *config);
int32_t Sys_UsrConfig_ClearMagicFlag(void);
int32_t Sys_UsrConfig_Load(void);
int32_t Sys_UsrConfig_Save(void);

#ifdef __cplusplus
}
#endif
#endif   /* __CONFIG_H__ */
