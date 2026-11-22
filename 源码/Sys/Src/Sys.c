/**
  ******************************************************************************
  * @file           : Sys.c
  * @brief          : 系统初始化和用户配置文件
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 DRVEXO.
  * All rights reserved.
  *
  *
  *
  ******************************************************************************
  */
/* Includes ------------------------------------------------------------------*/
#include "Sys.h"
#include "DRVEXO_IMU.h"
#include "APP_ISM6DSO.h"
#include "APP_LPS27HHTW.h"
#include "DRVEXO_Scheduler.h"
#include "APP_FDCAN.h"
#include "Device_IO_Control.h"
#include "Device_W25N01KV.h"
#include "APP_Control.h"
#include "User_Data.h"
#include <stddef.h>
/* Define ------------------------------------------------------------------*/
#define SYS_USRCONFIG_WRITE_ALIGN      16U
#define SYS_USRCONFIG_WRITE_SIZE       (((sizeof(struct Usr_Config_t) + (SYS_USRCONFIG_WRITE_ALIGN - 1U)) / SYS_USRCONFIG_WRITE_ALIGN) * SYS_USRCONFIG_WRITE_ALIGN)
#define SYS_USRCONFIG_FLASH_RETRY      3U

typedef char Sys_UsrConfigSizeCheck[(sizeof(struct Usr_Config_t) == 48U) ? 1 : -1];
typedef char Sys_UsrConfigMagicOffsetCheck[(offsetof(struct Usr_Config_t, magic_flag) == 4U) ? 1 : -1];
typedef char Sys_UsrConfigVersionOffsetCheck[(offsetof(struct Usr_Config_t, version) == 40U) ? 1 : -1];

/* Variable ------------------------------------------------------------------*/
struct sys_err_t sys_err;
struct sys_ready_t sys_ready;
struct Usr_Config_t Usr_Config;
struct Firmware_Version_Data_st Firmware_Version_data;

/* Function ------------------------------------------------------------------*/

/**
* @brief 将三段版本号编码为32位版本值
* @param v1 主版本号
* @param v2 次版本号
* @param v3 修订版本号
* @return 32位版本值
*/
static uint32_t sys_firmware_version_get(uint16_t v1, uint16_t v2, uint16_t v3)
{
    return (((uint32_t)v1 & 0x03FFU) << 22U) |
           (((uint32_t)v2 & 0x03FFU) << 12U) |
           ((uint32_t)v3 & 0x0FFFU);
}

/**
* @brief 将32位版本值拆分为三段版本号
* @param version 32位版本值
* @param v1 主版本号输出指针
* @param v2 次版本号输出指针
* @param v3 修订版本号输出指针
* @return 无
*/
static void sys_firmware_version_write(uint32_t version,
                                       uint16_t *v1,
                                       uint16_t *v2,
                                       uint16_t *v3)
{
    *v1 = (uint16_t)((version >> 22U) & 0x03FFU);
    *v2 = (uint16_t)((version >> 12U) & 0x03FFU);
    *v3 = (uint16_t)(version & 0x0FFFU);
}

/**
* @brief 清除内部Flash操作标志，避免残留错误影响下一次擦写
* @param 无
* @return 无
*/
static void Sys_UsrConfig_ClearFlashFlag(void)
{
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS | FLASH_FLAG_EOP);
}

/**
* @brief 设置用户配置默认值
* @param 无
* @return 无
*/
void Sys_UsrConfig_SetDefault(void)
{
    memset(&Usr_Config, 0, sizeof(Usr_Config));
    Usr_Config.brightness = 100U;
    Usr_Config.volume = 1U;
    Usr_Config.motor_cali_flag = 0U;
    Usr_Config.magic_flag = MAGIC_FLAG;
    Usr_Config.SN_SN = 0U;
    Usr_Config.fan_check_result = 0U;
    Usr_Config.speaker_check_result = 0U;
    Usr_Config.key_rgb_check_result = 0U;
    Usr_Config.active_result = 0U;
    Usr_Config.left_motor_direction = 0U;
    Usr_Config.right_motor_direction = 0U;
    Usr_Config.smooth_assist_flag = 0U;
    Usr_Config.temperature_mode = 1U;
    Usr_Config.low_speed_mode_flag = 0U;
    Usr_Config.version = sys_firmware_version_get(APP_VERSION_0,
                                                  APP_VERSION_1,
                                                  APP_VERSION_2);
}

/**
* @brief 从内部Flash读取用户配置
* @param config 用户配置缓存
* @return LY_OK表示成功，负值表示失败
*/
int32_t Sys_UsrConfig_Read(struct Usr_Config_t *config)
{
    if(config == NULL)
    {
        return -LY_ERR_INVALID;
    }

    memcpy(config, (const void *)USRCONFIG_START_ADDR, sizeof(struct Usr_Config_t));

    return LY_OK;
}

/**
* @brief 擦除用户配置Flash区域
* @param 无
* @return LY_OK表示成功，负值表示失败
*/
int32_t Sys_UsrConfig_Erase(void)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t sector_error = 0xFFFFFFFFU;
    uint32_t retry;
    int32_t ret = LY_OK;

    memset(&erase, 0, sizeof(erase));
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = USRCONFIG_BANK;
    erase.Sector = USRCONFIG_SECTOR;
    erase.NbSectors = 1U;

    if(HAL_FLASH_Unlock() != HAL_OK)
    {
        return -LY_ERR;
    }

    ret = -LY_ERR;
    for(retry = 0U; retry < SYS_USRCONFIG_FLASH_RETRY; retry++)
    {
        sector_error = 0xFFFFFFFFU;
        Sys_UsrConfig_ClearFlashFlag();
        if(HAL_FLASHEx_Erase(&erase, &sector_error) == HAL_OK)
        {
            ret = LY_OK;
            break;
        }
    }

    if(HAL_FLASH_Lock() != HAL_OK)
    {
        ret = -LY_ERR;
    }

    return ret;
}

/**
* @brief 将用户配置写入内部Flash
* @param config 用户配置数据
* @return LY_OK表示成功，负值表示失败
*/
int32_t Sys_UsrConfig_Write(const struct Usr_Config_t *config)
{
    union
    {
        struct Usr_Config_t data;
        uint8_t buf[SYS_USRCONFIG_WRITE_SIZE];
    } write_data;
    uint32_t offset;
    int32_t ret = LY_OK;

    if(config == NULL)
    {
        return -LY_ERR_INVALID;
    }

    if(SYS_USRCONFIG_WRITE_SIZE > USRCONFIG_SIZE)
    {
        return -LY_ERR_INVALID;
    }

    memset(write_data.buf, 0xFF, sizeof(write_data.buf));
    memcpy(&write_data.data, config, sizeof(*config));

    if(HAL_FLASH_Unlock() != HAL_OK)
    {
        return -LY_ERR;
    }

    Sys_UsrConfig_ClearFlashFlag();
    for(offset = 0U; offset < SYS_USRCONFIG_WRITE_SIZE; offset += SYS_USRCONFIG_WRITE_ALIGN)
    {
        Sys_UsrConfig_ClearFlashFlag();
        if(HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD,
                             USRCONFIG_START_ADDR + offset,
                             (uint32_t)&write_data.buf[offset]) != HAL_OK)
        {
            ret = -LY_ERR;
            break;
        }
    }

    if(HAL_FLASH_Lock() != HAL_OK)
    {
        ret = -LY_ERR;
    }

    return ret;
}

/**
* @brief 清除用户配置魔法标志位
* @param 无
* @return LY_OK表示成功，负值表示失败
*/
int32_t Sys_UsrConfig_ClearMagicFlag(void)
{
    return Sys_UsrConfig_Erase();
}

/**
* @brief 加载用户配置，魔法标志不匹配时使用默认值
* @param 无
* @return LY_OK表示成功，负值表示失败
*/
int32_t Sys_UsrConfig_Load(void)
{
    struct Usr_Config_t flash_config;

    if(Sys_UsrConfig_Read(&flash_config) != LY_OK)
    {
        Sys_UsrConfig_SetDefault();
        return -LY_ERR;
    }

    if(flash_config.magic_flag != MAGIC_FLAG)
    {
        Sys_UsrConfig_SetDefault();
        if(Sys_UsrConfig_Save() != LY_OK)
        {
            sys_err.usrconfig_save_err_cnt++;
            return -LY_ERR;
        }
        return LY_OK;
    }

    Usr_Config = flash_config;
    if(Usr_Config.version == 0xFFFFFFFFU)
    {
        Usr_Config.version = sys_firmware_version_get(APP_VERSION_0,
                                                      APP_VERSION_1,
                                                      APP_VERSION_2);
        if(Sys_UsrConfig_Save() != LY_OK)
        {
            sys_err.usrconfig_save_err_cnt++;
            return -LY_ERR;
        }
    }

    if(Usr_Config.motor_cali_flag > 1U)
    {
        Usr_Config.motor_cali_flag = 0U;
    }

    if(Usr_Config.SN_SN == 0xFFFFFFFFFFFFFFFFULL)
    {
        Usr_Config.SN_SN = 0U;
    }
    if(Usr_Config.fan_check_result > 1U)
    {
        Usr_Config.fan_check_result = 0U;
    }
    if(Usr_Config.speaker_check_result > 1U)
    {
        Usr_Config.speaker_check_result = 0U;
    }
    if(Usr_Config.key_rgb_check_result > 1U)
    {
        Usr_Config.key_rgb_check_result = 0U;
    }
    if(Usr_Config.active_result > 1U)
    {
        Usr_Config.active_result = 0U;
    }
    if(Usr_Config.left_motor_direction > 1U)
    {
        Usr_Config.left_motor_direction = 0U;
    }
    if(Usr_Config.right_motor_direction > 1U)
    {
        Usr_Config.right_motor_direction = 0U;
    }
    if(Usr_Config.smooth_assist_flag > 1U)
    {
        Usr_Config.smooth_assist_flag = 0U;
    }
    if(Usr_Config.temperature_mode > 2U)
    {
        Usr_Config.temperature_mode = 1U;
    }
    if(Usr_Config.low_speed_mode_flag > 1U)
    {
        Usr_Config.low_speed_mode_flag = 0U;
    }

    return LY_OK;
}

/**
* @brief 保存当前用户配置到内部Flash
* @param 无
* @return LY_OK表示成功，负值表示失败
*/
int32_t Sys_UsrConfig_Save(void)
{
    Usr_Config.magic_flag = MAGIC_FLAG;

    if(Sys_UsrConfig_Erase() != LY_OK)
    {
        sys_err.usrconfig_erase_err_cnt++;
        return -LY_ERR;
    }

    if(Sys_UsrConfig_Write(&Usr_Config) != LY_OK)
    {
        return -LY_ERR;
    }

    return LY_OK;
}

/**
* @brief 系统初始化
* @param 无
* @return LY_OK表示成功
*/
int Sys_Init(void)
{
    uint8_t current_core_error_status;
    uint8_t last_core_error_status = 0xFFU;
    uint32_t core_error_send_tick = 0U;
    uint16_t version_v1;
    uint16_t version_v2;
    uint16_t version_v3;

    memset(&Firmware_Version_data, 0, sizeof(Firmware_Version_data));
    Firmware_Version_data.core.version = sys_firmware_version_get(APP_VERSION_0,
                                                                   APP_VERSION_1,
                                                                   APP_VERSION_2);
    Firmware_Version_data.core.version_buf[0] = APP_VERSION_0;
    Firmware_Version_data.core.version_buf[1] = APP_VERSION_1;
    Firmware_Version_data.core.version_buf[2] = APP_VERSION_2;

    Device_EN_5V_Write(1);
    Device_EN_3V3_Write(1);
    Device_EN_VM_Write(1);
    /* 当前固件版本以Bootloader在内部Flash保存的OTA版本为准。 */
    Firmware_Version_data.core.version = Usr_Config.version;
    sys_firmware_version_write(Usr_Config.version, &version_v1, &version_v2, &version_v3);
    Firmware_Version_data.core.version_buf[0] = (uint8_t)version_v1;
    Firmware_Version_data.core.version_buf[1] = (uint8_t)version_v2;
    Firmware_Version_data.core.version_buf[2] = (uint8_t)version_v3;
    
    #if(USRCONFIG_CLEAR_MAGIC_FLAG == 1U)
    if(Sys_UsrConfig_ClearMagicFlag() != LY_OK)
    {
        sys_err.usrconfig_erase_err_cnt++;
    }
    #endif

    HAL_Delay(100);

    int8_t ret = 0;
    IMU_Data_Init();
    ret = ISM6DSO_Init();
    if(ret == 0)
    {
        Sub_IMU_Flag = 0;
        sys_ready.IMU_Ready = 1;
    }
    
    else if(ret == 1)
    {
        Sub_IMU_Flag = 1;
        sys_ready.IMU_Ready = 1;
    }
    else
        sys_err.IMU_Init_err_cnt++;
    if(LPS27HHTx_Init()!=0)
    {
        sys_err.Barometer_Init_err_cnt++;
    }
    else
    {
        sys_ready.Baro_Ready = 1;
    }
    HAL_GPIO_WritePin(FLASH_WP_GPIO_Port,FLASH_WP_Pin,GPIO_PIN_SET);
    HAL_GPIO_WritePin(FLASH_HOLD_GPIO_Port,FLASH_HOLD_Pin,GPIO_PIN_SET);
    if(W25N01KV_Init() != LY_OK)
    {
        sys_err.Flash_Init_err_cnt++;
    }
    else
    {
        sys_ready.Flash_Ready = 1U;
    }
    
    #if(TEST_IN == 1)
    Usr_Config.brightness = 100U;
    Usr_Config.volume = 1U;
    Usr_Config.motor_cali_flag = 1U;
    Usr_Config.magic_flag = MAGIC_FLAG;
    Usr_Config.SN_SN = 0U;
    Usr_Config.fan_check_result = 1U;
    Usr_Config.speaker_check_result = 1U;
    Usr_Config.key_rgb_check_result = 1U;
    Usr_Config.active_result = 1U;
    Usr_Config.left_motor_direction = 0U;
    Usr_Config.right_motor_direction = 0U;
    #endif
    if(APP_FDCAN_Init() != LY_OK)
    {
        sys_err.FDCAN_Init_err_cnt++;
    }
    Scheduler_Init();
	HAL_Delay(3000);
    HAL_TIM_Base_Start_IT(&htim7);

    /* 后台任务已启动，未连接的可选外设不阻塞用户主入口。 */
    sys_ready.all_ready = 1U;
    return LY_OK;
}
