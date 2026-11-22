/**
  ******************************************************************************
  * @file           : Platform_UART.c
  * @brief          : UART平台层文件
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
#include "Platform_UART.h"
#include "Platform_GPIO.h"
/* Define ------------------------------------------------------------------*/

/* Function ------------------------------------------------------------------*/
static int32_t platform_init(void *ctx);
static int32_t platform_write(void *handle, uint32_t key, const void *bufp, uint16_t len);
static int32_t platform_write_dma(void *handle, uint32_t key, const void *bufp, uint16_t len);
static int32_t platform_callback(void *ctx);

/* Variable ------------------------------------------------------------------*/
static struct platform_uart_priv_data_t platform_priv_cat_data;
stmdev_ctx_t platform_uart_voice_dev =
{
    .handle = &huart6,
    .write = platform_write,
    .priv_data = &platform_gpio_voice_busy_dev,
};

stmdev_ctx_t platform_uart_cat_dev =
{
    .handle = &huart2,
    .write = platform_write_dma,
    .init = platform_init,
    .callback = platform_callback,
    .priv_data = &platform_priv_cat_data,
};

stmdev_ctx_t platform_uart_user_dev =
{
    .handle = &huart1,
    .write = platform_write_dma,
};



/* Function ------------------------------------------------------------------*/

/**
* @brief 启动通用串口DMA接收
* @param huart 串口句柄
* @param priv 串口私有数据指针
* @return HAL状态
*/
static HAL_StatusTypeDef platform_receive_start(UART_HandleTypeDef *huart,struct platform_uart_priv_data_t *priv)
{
    HAL_StatusTypeDef HAL_Status;
    if((huart == NULL) || (priv == NULL))
    {
        return HAL_ERROR;
    }

    /* 重新启动接收前先停止旧DMA，避免重复初始化时HAL_BUSY */
    HAL_UART_DMAStop(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FLAG(huart, UART_FLAG_RXNE);
    __HAL_DMA_SET_COUNTER(huart->hdmarx, PLATFORM_UART_RX_BUF_SIZE);

    HAL_Status = HAL_UART_Receive_DMA(huart, priv->rx_dma_buf, PLATFORM_UART_RX_BUF_SIZE);
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
    return HAL_Status;
}

/**
* @brief 初始化通用串口平台层
* @param ctx 串口设备上下文
* @return 初始化结果
*/
static int32_t platform_init(void *ctx)
{
    stmdev_ctx_t *dev = (stmdev_ctx_t *)ctx;
    if(dev == 0)
        return -LY_ERR_INVALID;
    memset(dev->priv_data, 0, sizeof(struct platform_uart_priv_data_t));
    if(platform_receive_start(dev->handle,dev->priv_data)!=HAL_OK)
    {
        return -LY_ERR_IO;
    }
    return LY_OK;
}


/**
* @brief 通过DMA发送串口数据
* @param handle 串口句柄
* @param bufp 发送数据指针
* @param len 发送数据长度
* @return 发送结果
*/
static int32_t platform_write_dma(void *ctx, uint32_t key, const void *bufp, uint16_t len)
{
    stmdev_ctx_t *dev = (stmdev_ctx_t *)ctx;
    const uint8_t *data = (const uint8_t *)bufp;
    if(len > PLATFORM_UART_TX_BUF_SIZE)
        return -LY_ERR_INVALID;
    if (HAL_UART_Transmit_DMA(dev->handle,data, len) != HAL_OK)
    {
        return -LY_ERR_IO;
    }
    return LY_OK;
}

/**
* @brief 发送语音模块数据
* @param handle 串口句柄
* @param bufp 发送数据指针
* @param len 发送数据长度
* @return 发送结果
*/
static int32_t platform_write(void *ctx, uint32_t key, const void *bufp, uint16_t len)
{
    stmdev_ctx_t *dev = (stmdev_ctx_t *)ctx;
    const uint8_t *data = (const uint8_t *)bufp;
    if ((dev == NULL) || (bufp == NULL) || (len == 0U))
    {
        return -LY_ERR_INVALID;
    }

    if (HAL_UART_Transmit(dev->handle,data, len,HAL_MAX_DELAY) != HAL_OK)
    {
        return -LY_ERR_IO;
    }

    return LY_OK;
}


/**
* @brief 读取语音模块忙状态
* @param 
* @return 忙状态
*/
uint8_t platform_is_busy(void *ctx)
{
    stmdev_ctx_t *dev = (stmdev_ctx_t *)ctx;
    stmdev_ctx_t *priv =(stmdev_ctx_t *)dev ->priv_data;
    uint32_t data;
    priv->read_value(priv,&data);
    return (uint8_t)data;
}

/**
* @brief 处理串口DMA空闲接收回调
* @param ctx 串口设备上下文
* @return 处理结果
*/
static int32_t platform_callback(void *ctx)
{
    stmdev_ctx_t *dev = (stmdev_ctx_t *)ctx;
    struct platform_uart_priv_data_t *priv;
    UART_HandleTypeDef *huart;
    uint16_t dma_len;
    int32_t ret = LY_OK;

    if(dev == NULL)
    {
        return -LY_ERR_INVALID;
    }
    priv = (struct platform_uart_priv_data_t *)dev->priv_data;
    huart = (UART_HandleTypeDef *)dev->handle;
    if((priv == NULL) || (huart == NULL))
    {
        return -LY_ERR_INVALID;
    }
    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) == RESET)
    {
        return -LY_ERR_NOT_READY;
    }
    __HAL_UART_CLEAR_IDLEFLAG(huart);
    dma_len = (uint16_t)(PLATFORM_UART_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart->hdmarx));
    HAL_UART_DMAStop(huart);
    if((dma_len > PLATFORM_UART_RX_BUF_SIZE) || (dma_len == 0U))
    {
        ret = -LY_ERR;
    }
    else if(priv->rx_flag != 1U)
    {
        memcpy(priv->receive_data, priv->rx_dma_buf, dma_len);
        priv->rx_len = dma_len;
        priv->rx_flag = 1U;
    }
    else
    {
        ret = -LY_ERR_BUSY;
    }
    
    if(platform_receive_start(huart,dev->priv_data)!=HAL_OK)
    {
        return -LY_ERR_IO;
    }
    return ret;
}
