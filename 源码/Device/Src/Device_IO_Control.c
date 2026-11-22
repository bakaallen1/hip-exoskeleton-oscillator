/**
  ******************************************************************************
  * @file           : Device_IO_Control.c
  * @brief          : IO控制设备层文件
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
#include "Device_IO_Control.h"


/* Define ------------------------------------------------------------------*/

/* Variable ------------------------------------------------------------------*/

/* Function ------------------------------------------------------------------*/
/**
* @brief 控制VM电源使能引脚
* @param data 0关闭，非0开启
* @return 控制结果
*/
int32_t Device_EN_VM_Write(uint8_t data)
{
    return platform_gpio_VM_dev.write_value(&platform_gpio_VM_dev, (uint32_t)data);
}

/**
* @brief 控制5V电源使能引脚
* @param data 0关闭，非0开启
* @return 控制结果
*/
int32_t Device_EN_5V_Write(uint8_t data)
{
    return platform_gpio_5V_dev.write_value(&platform_gpio_5V_dev, (uint32_t)data);
}



/**
* @brief 控制3V3电源使能引脚
* @param data 0关闭，非0开启
* @return 控制结果
*/
int32_t Device_EN_3V3_Write(uint8_t data)
{
    return platform_gpio_3V3_dev.write_value(&platform_gpio_3V3_dev, (uint32_t)data);
}

/**
* @brief 控制LED引脚电平
* @param data 0输出低电平，非0输出高电平
* @return 控制结果
*/
int32_t Device_LED_Write(uint8_t data)
{
    return platform_gpio_led_dev.write_value(&platform_gpio_led_dev, (uint32_t)data);
}

/**
* @brief 控制Cat模块PWRKEY引脚电平
* @param data 0输出低电平，非0输出高电平
* @return 控制结果
*/
int32_t Device_CatPwr_Write(uint8_t data)
{
    return platform_gpio_catpwr_dev.write_value(&platform_gpio_catpwr_dev, (uint32_t)data);
}

/**
* @brief 控制Cat模块RESET引脚电平
* @param data 0输出低电平，非0输出高电平
* @return 控制结果
*/
int32_t Device_CatRst_Write(uint8_t data)
{
    return platform_gpio_catrst_dev.write_value(&platform_gpio_catrst_dev, (uint32_t)data);
}
/**
* @brief 翻转LED引脚电平
* @param 无
* @return 控制结果
*/
int32_t Device_LED_Toggle(void)
{
    uint32_t data;

    if(platform_gpio_led_dev.read_value(&platform_gpio_led_dev, &data) != LY_OK)
    {
        return -LY_ERR;
    }

    return platform_gpio_led_dev.write_value(&platform_gpio_led_dev, (data == 0U) ? 1U : 0U);
}
