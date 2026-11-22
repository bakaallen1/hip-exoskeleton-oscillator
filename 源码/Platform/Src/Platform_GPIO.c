/**
  ******************************************************************************
  * @file           : Platform_GPIO.c
  * @brief          : GPIO平台层c文件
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

#include "Platform_GPIO.h"

/* Define ------------------------------------------------------------------*/


/* Variable ------------------------------------------------------------------*/
static int32_t platform_write(void *handle,const uint32_t data);
static int32_t platform_read(void *handle,uint32_t *data);
//外置flash
stmdev_ctx_t platform_gpio_flash_wp_dev =
{
    .handle = FLASH_WP_GPIO_Port,
    .io = FLASH_WP_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};
stmdev_ctx_t platform_gpio_flash_hold_dev =
{
    .handle = FLASH_HOLD_GPIO_Port,
    .io = FLASH_HOLD_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};
//spi的片选
stmdev_ctx_t platform_gpio_cs1_dev =
{
    .handle = SPI1_CS_GPIO_Port,
    .io = SPI1_CS_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};
stmdev_ctx_t platform_gpio_cs2_dev =
{
    .handle = SPI2_CS_GPIO_Port,
    .io = SPI2_CS_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};
stmdev_ctx_t platform_gpio_cs3_dev =
{
    .handle = SPI3_CS_GPIO_Port,
    .io = SPI3_CS_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};
stmdev_ctx_t platform_gpio_cs4_dev =
{
    .handle = SPI4_CS_GPIO_Port,
    .io = SPI4_CS_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};

//电源控制
stmdev_ctx_t platform_gpio_VM_dev =
{
    .handle = EN_VM_GPIO_Port,
    .io = EN_VM_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};
stmdev_ctx_t platform_gpio_5V_dev =
{
    .handle = EN_5V_GPIO_Port,
    .io = EN_5V_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};
stmdev_ctx_t platform_gpio_3V3_dev =
{
    .handle = EN_3V3_GPIO_Port,
    .io = EN_3V3_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};
//FDCAN
stmdev_ctx_t platform_gpio_fdcan_stb_dev =
{
    .handle = FDCAN_STB_GPIO_Port,
    .io = FDCAN_STB_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};
stmdev_ctx_t platform_gpio_fdcan2_stb_dev =
{
    .handle = FDCAN2_STB_GPIO_Port,
    .io = FDCAN2_STB_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};
//语音空闲引脚
stmdev_ctx_t platform_gpio_voice_busy_dev =
{
    .handle = VOICE_BUSY_GPIO_Port,
    .io = VOICE_BUSY_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};
//LED
stmdev_ctx_t platform_gpio_led_dev =
{
    .handle = LED_GPIO_Port,
    .io = LED_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};
//Cat
stmdev_ctx_t platform_gpio_catpwr_dev =
{
    .handle = CAT_PWR_GPIO_Port,
    .io = CAT_PWR_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};
stmdev_ctx_t platform_gpio_catrst_dev =
{
    .handle = CAT_RESET_GPIO_Port,
    .io = CAT_RESET_Pin,
    .write_value = platform_write,
    .read_value = platform_read,
};
/* Function ------------------------------------------------------------------*/

/**
* @brief 写GPIO单个引脚电平
* @param ctx GPIO平台设备上下文
* @param data 0为低电平，非0为高电平
* @return 写入结果
*/
static int32_t platform_write(void *ctx,const uint32_t data)
{
    stmdev_ctx_t *dev = (stmdev_ctx_t *)ctx;
    GPIO_TypeDef *gpio_port = (GPIO_TypeDef *)dev->handle;
    GPIO_PinState pin_state;

    if (gpio_port == 0)
    {
        return -LY_ERR_INVALID;
    }

    pin_state = (data == 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET;
    HAL_GPIO_WritePin(gpio_port, (uint16_t)dev->io, pin_state);

    return LY_OK;
}

/**
* @brief 读取GPIO单个引脚电平
* @param ctx GPIO平台设备上下文
* @param data 读取到的电平
* @return 读取结果
*/
static int32_t platform_read(void *ctx,uint32_t *data)
{
    stmdev_ctx_t *dev = (stmdev_ctx_t *)ctx;
    GPIO_TypeDef *gpio_port = (GPIO_TypeDef *)dev->handle;

    if ((gpio_port == 0) || (data == 0))
    {
        return -LY_ERR_INVALID;
    }

    *data = (uint32_t)HAL_GPIO_ReadPin(gpio_port, (uint16_t)dev->io);

    return LY_OK;
}
