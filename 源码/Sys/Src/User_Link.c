/**
  ******************************************************************************
  * @file           : User_Link.c
  * @brief          : 与 Jetson 的串口报文协议（第一阶段：只收发和统计，不参与控制）。
  *
  * 帧格式：0xAA 0x55 | ID | LEN | SEQ | DATA[LEN] | CRC16（CCITT-FALSE，覆盖 ID..DATA，小端）
  * 发送：0x10 髋关节、0x11 IMU、0x12 助力状态（100 Hz），0x13 链路状态、0x1F 诊断（10 Hz）。
  * 接收：0x20 预测结果、0x21 心跳与模式。收到的数据只做校验、统计和回显，
  *       不用于控制电机。第二阶段接入控制前须另行实现安全规则（见 PROTOCOL.md 第 3 节）。
  ******************************************************************************
  */

#include "User_Link.h"

#include "config.h"

#if (USER_LINK_PROTOCOL == 1U)

#include "Platform_UART.h"
#include "Sys.h"
#include "User_Data.h"
#include "User_main.h"
#include "Vofa_Info.h"
#include "usart.h"

#include <string.h>

#define LINK_SOF0              0xAAU
#define LINK_SOF1              0x55U
#define LINK_MAX_DATA          64U
#define LINK_OVERHEAD          7U
#define LINK_FIRMWARE_VERSION  54U

#define LINK_ID_HIP            0x10U
#define LINK_ID_IMU            0x11U
#define LINK_ID_ASSIST         0x12U
#define LINK_ID_STATUS         0x13U
#define LINK_ID_DIAG           0x1FU
#define LINK_ID_PREDICT        0x20U
#define LINK_ID_HEARTBEAT      0x21U

#define LINK_PREDICT_LEN       56U
#define LINK_HEARTBEAT_LEN     4U
#define LINK_PREDICT_STEPS     6U
#define LINK_DIAG_FIRST_CH     23U
#define LINK_DIAG_LAST_CH      65U
#define LINK_DIAG_PER_PAGE     15U
#define LINK_DIAG_PAGES        3U

#define LINK_RX_RING_SIZE      512U       /* 2 的幂 */
#define LINK_RX_CHUNK_SIZE     64U
#define LINK_TX_BUF_SIZE       320U

/* ---------------------------------------------------------------- 发送 */
static uint8_t s_tx_buf[LINK_TX_BUF_SIZE];   /* DMA 发送期间不得改写，发送前检查 gState */
static uint16_t s_tx_len;
static uint8_t s_tx_seq[16];                  /* 按 ID 低 4 位分别计数 */
static uint32_t s_cycle;
static uint8_t s_diag_page;
static float s_diag_channel[66];

/* ---------------------------------------------------------------- 接收 */
static uint8_t s_rx_chunk[LINK_RX_CHUNK_SIZE];
static volatile uint8_t s_rx_ring[LINK_RX_RING_SIZE];
static volatile uint16_t s_rx_head;           /* 只由中断写 */
static volatile uint16_t s_rx_tail;           /* 只由发送任务写 */
static volatile uint32_t s_rx_uart_errors;    /* 串口错误、环形缓冲溢出、重启接收失败的总数 */
static volatile uint32_t s_rx_overrun;        /* 溢出（ORE）：中断来不及取走字节 */
static volatile uint32_t s_rx_frame_errors;   /* 帧错误（FE）：常见于波特率偏差 */
static volatile uint32_t s_rx_noise_errors;   /* 噪声（NE）：常见于线路干扰 */
static volatile uint32_t s_rx_ring_full;      /* 环形缓冲满：发送任务处理不及时 */
static uint8_t s_link_started;

static uint8_t s_frame[LINK_OVERHEAD + LINK_MAX_DATA];
static uint16_t s_frame_len;
static uint32_t s_rx_ok;
static uint32_t s_rx_crc_errors;
static uint32_t s_rx_seq_gaps;
static uint8_t s_rx_last_seq[2];
static uint8_t s_rx_seq_valid[2];

/* 最近一次有效的预测与心跳。第一阶段只用于回显和统计。 */
static uint32_t s_echo_ref_cycle;
static uint32_t s_predict_tick;
static uint8_t s_predict_seen;
static uint8_t s_mode_request;
static uint32_t s_heartbeat_tick;
static float s_predict_left_rad[LINK_PREDICT_STEPS];
static float s_predict_right_rad[LINK_PREDICT_STEPS];

static uint16_t link_crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    while (length-- > 0U)
    {
        crc ^= (uint16_t)((uint16_t)(*data++) << 8);
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            crc = ((crc & 0x8000U) != 0U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void put_u16(uint8_t *p, uint16_t v) { memcpy(p, &v, sizeof(v)); }
static void put_u32(uint8_t *p, uint32_t v) { memcpy(p, &v, sizeof(v)); }
static void put_f32(uint8_t *p, float v) { memcpy(p, &v, sizeof(v)); }

static void link_put(uint8_t id, const uint8_t *data, uint8_t length)
{
    uint8_t *frame;
    uint16_t crc;

    if ((length > LINK_MAX_DATA) || ((uint32_t)s_tx_len + LINK_OVERHEAD + length > LINK_TX_BUF_SIZE))
    {
        return;
    }
    frame = &s_tx_buf[s_tx_len];
    frame[0] = LINK_SOF0;
    frame[1] = LINK_SOF1;
    frame[2] = id;
    frame[3] = length;
    frame[4] = s_tx_seq[id & 0x0FU]++;
    memcpy(&frame[5], data, length);
    crc = link_crc16(&frame[2], (uint16_t)(3U + length));
    frame[5U + length] = (uint8_t)(crc & 0xFFU);
    frame[6U + length] = (uint8_t)(crc >> 8);
    s_tx_len = (uint16_t)(s_tx_len + LINK_OVERHEAD + length);
}

static void link_rx_restart(void)
{
    if (HAL_UARTEx_ReceiveToIdle_IT(&huart1, s_rx_chunk, LINK_RX_CHUNK_SIZE) != HAL_OK)
    {
        s_rx_uart_errors++;
    }
}

/* USART1 中断：把收到的字节放入环形缓冲，并立即重新开始接收。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if ((huart->Instance != USART1) || (s_link_started == 0U))
    {
        return;
    }
    for (uint16_t i = 0U; (i < Size) && (i < LINK_RX_CHUNK_SIZE); i++)
    {
        const uint16_t next = (uint16_t)((s_rx_head + 1U) & (LINK_RX_RING_SIZE - 1U));
        if (next == s_rx_tail)
        {
            s_rx_uart_errors++;
            s_rx_ring_full++;
            break;
        }
        s_rx_ring[s_rx_head] = s_rx_chunk[i];
        s_rx_head = next;
    }
    link_rx_restart();
}

/* 溢出、帧错误等会中止 HAL 接收，这里重新开始。发送侧的错误不影响接收。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if ((huart->Instance != USART1) || (s_link_started == 0U))
    {
        return;
    }
    s_rx_uart_errors++;
    if ((huart->ErrorCode & HAL_UART_ERROR_ORE) != 0U) { s_rx_overrun++; }
    if ((huart->ErrorCode & HAL_UART_ERROR_FE) != 0U) { s_rx_frame_errors++; }
    if ((huart->ErrorCode & HAL_UART_ERROR_NE) != 0U) { s_rx_noise_errors++; }
    if (huart->RxState == HAL_UART_STATE_READY)
    {
        link_rx_restart();
    }
}

static void link_track_seq(uint8_t slot, uint8_t seq)
{
    if (s_rx_seq_valid[slot] != 0U)
    {
        s_rx_seq_gaps += (uint8_t)(seq - s_rx_last_seq[slot] - 1U);
    }
    s_rx_last_seq[slot] = seq;
    s_rx_seq_valid[slot] = 1U;
}

static void link_handle_frame(void)
{
    const uint8_t id = s_frame[2];
    const uint8_t length = s_frame[3];
    const uint8_t seq = s_frame[4];
    const uint8_t *data = &s_frame[5];
    const uint16_t crc = (uint16_t)(s_frame[5U + length] | ((uint16_t)s_frame[6U + length] << 8));

    if (link_crc16(&s_frame[2], (uint16_t)(3U + length)) != crc)
    {
        s_rx_crc_errors++;
        return;
    }
    s_rx_ok++;
    if ((id == LINK_ID_PREDICT) && (length == LINK_PREDICT_LEN))
    {
        link_track_seq(0U, seq);
        memcpy(&s_echo_ref_cycle, &data[0], sizeof(s_echo_ref_cycle));
        memcpy(s_predict_left_rad, &data[8], sizeof(s_predict_left_rad));
        memcpy(s_predict_right_rad, &data[32], sizeof(s_predict_right_rad));
        s_predict_tick = HAL_GetTick();
        s_predict_seen = 1U;
    }
    else if ((id == LINK_ID_HEARTBEAT) && (length == LINK_HEARTBEAT_LEN))
    {
        link_track_seq(1U, seq);
        s_mode_request = data[0];
        s_heartbeat_tick = HAL_GetTick();
    }
    /* 其他 ID 忽略，便于以后扩展。 */
}

static void link_parse_byte(uint8_t b)
{
    if (s_frame_len == 0U)
    {
        if (b == LINK_SOF0)
        {
            s_frame[s_frame_len++] = b;
        }
        return;
    }
    if (s_frame_len == 1U)
    {
        if (b == LINK_SOF1)
        {
            s_frame[s_frame_len++] = b;
        }
        else
        {
            s_frame_len = (b == LINK_SOF0) ? 1U : 0U;
        }
        return;
    }
    s_frame[s_frame_len++] = b;
    if ((s_frame_len == 4U) && (s_frame[3] > LINK_MAX_DATA))
    {
        s_rx_crc_errors++;
        s_frame_len = 0U;
        return;
    }
    if ((s_frame_len >= 5U) && (s_frame_len == (uint16_t)(LINK_OVERHEAD + s_frame[3])))
    {
        link_handle_frame();
        s_frame_len = 0U;
    }
}

void User_Link_Init(void)
{
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_frame_len = 0U;
    s_link_started = 1U;
    /* CubeMX 默认关闭 FIFO，收到的字节须在 21.7 us 内取走；同优先级的电机 CAN、DMA 中断会造成溢出。
     * 打开 8 字节接收 FIFO，可容忍约 170 us 的中断延迟。 */
    if (HAL_UARTEx_EnableFifoMode(&huart1) != HAL_OK)
    {
        s_rx_uart_errors++;
    }
    link_rx_restart();
}

void User_Link_Task(uint16_t dT_ms)
{
    HipExoControl_DebugSnapshot debug;
    uint8_t d[LINK_MAX_DATA];
    uint8_t flags;
    uint32_t age_ms;
    int32_t ret;

    (void)dT_ms;
    (void)s_mode_request;
    (void)s_heartbeat_tick;

    while (s_rx_tail != s_rx_head)
    {
        const uint8_t b = s_rx_ring[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1U) & (LINK_RX_RING_SIZE - 1U));
        link_parse_byte(b);
    }

    s_cycle++;   /* 发送失败时也递增，Jetson 由周期号跳号得知丢了哪些周期 */
    if (huart1.gState != HAL_UART_STATE_READY)
    {
        sys_err.User_UART_tx_err_cnt++;
        return;
    }

    memset(&debug, 0, sizeof(debug));
    HipExo_Debug_GetSnapshot(&debug);
    s_tx_len = 0U;

    /* 0x10 髋关节状态 */
    put_u32(&d[0], s_cycle);
    put_u32(&d[4], HAL_GetTick());
    put_f32(&d[8], debug.input.left.angle_rad);
    put_f32(&d[12], debug.input.right.angle_rad);
    put_f32(&d[16], debug.input.left.velocity_rad_s);
    put_f32(&d[20], debug.input.right.velocity_rad_s);
    link_put(LINK_ID_HIP, d, 24U);

    /* 0x11 IMU（与 IMU 更新同在 TIM7 中断的调度器中执行，三轴值来自同一次更新） */
    put_u32(&d[0], s_cycle);
    put_u32(&d[4], User_IMU_Update_Count);
    put_f32(&d[8], User_IMU_Data.user_acc.x);
    put_f32(&d[12], User_IMU_Data.user_acc.y);
    put_f32(&d[16], User_IMU_Data.user_acc.z);
    put_f32(&d[20], User_IMU_Data.user_gyro.x);
    put_f32(&d[24], User_IMU_Data.user_gyro.y);
    put_f32(&d[28], User_IMU_Data.user_gyro.z);
    link_put(LINK_ID_IMU, d, 32U);

    /* 0x12 助力状态。bit5（外部控制生效）第一阶段恒为 0。 */
    flags = (uint8_t)(((debug.motor_enabled != 0U) ? 0x01U : 0U) |
                      ((debug.assist_requested != 0U) ? 0x02U : 0U) |
                      ((debug.motor_feedback_ready != 0U) ? 0x04U : 0U) |
                      ((debug.zero_calibrated != 0U) ? 0x08U : 0U) |
                      ((debug.start_stop_debug.imu_dropout_shape != 0U) ? 0x10U : 0U));
    put_u32(&d[0], s_cycle);
    put_f32(&d[4], debug.input.left.torque_nm);
    put_f32(&d[8], debug.input.right.torque_nm);
    put_f32(&d[12], debug.sent_left_human_torque_nm);
    put_f32(&d[16], debug.sent_right_human_torque_nm);
    d[20] = flags;
    d[21] = debug.assist_level;
    d[22] = (uint8_t)debug.start_stop_output.state;
    d[23] = (uint8_t)debug.start_stop_output.stop_reason;
    put_u32(&d[24], s_echo_ref_cycle);
    link_put(LINK_ID_ASSIST, d, 28U);

    /* 0x13 链路状态，10 Hz */
    if ((s_cycle % 10U) == 0U)
    {
        age_ms = (s_predict_seen != 0U) ? (HAL_GetTick() - s_predict_tick) : 0xFFFFU;
        put_u32(&d[0], s_cycle);
        put_u16(&d[4], LINK_FIRMWARE_VERSION);
        put_u16(&d[6], (uint16_t)((age_ms > 0xFFFFU) ? 0xFFFFU : age_ms));
        put_u32(&d[8], sys_err.User_UART_tx_err_cnt);
        put_u32(&d[12], s_rx_ok);
        put_u32(&d[16], s_rx_crc_errors);
        put_u32(&d[20], s_rx_seq_gaps);
        put_u32(&d[24], s_rx_uart_errors);
        put_u32(&d[28], s_rx_overrun);
        put_u32(&d[32], s_rx_frame_errors);
        put_u32(&d[36], s_rx_noise_errors);
        put_u32(&d[40], s_rx_ring_full);
        link_put(LINK_ID_STATUS, d, 44U);
    }

    /* 0x1F 诊断，10 Hz，三页轮发：VOFA 23–65 号通道 */
    if ((s_cycle % 10U) == 5U)
    {
        Vofa_Info_Fill(&debug, s_diag_channel);
        d[0] = s_diag_page;
        for (uint8_t k = 0U; k < LINK_DIAG_PER_PAGE; k++)
        {
            const uint32_t ch = LINK_DIAG_FIRST_CH + (uint32_t)s_diag_page * LINK_DIAG_PER_PAGE + k;
            put_f32(&d[1U + 4U * k], (ch <= LINK_DIAG_LAST_CH) ? s_diag_channel[ch] : 0.0f);
        }
        link_put(LINK_ID_DIAG, d, (uint8_t)(1U + 4U * LINK_DIAG_PER_PAGE));
        s_diag_page = (uint8_t)((s_diag_page + 1U) % LINK_DIAG_PAGES);
    }

    ret = platform_uart_user_dev.write(&platform_uart_user_dev, 0U, s_tx_buf, s_tx_len);
    if (ret < 0)
    {
        sys_err.User_UART_tx_err_cnt++;
    }
}

#else  /* USER_LINK_PROTOCOL == 0：使用 VOFA JustFloat 输出，本模块不参与编译 */

void User_Link_Init(void) {}
void User_Link_Task(uint16_t dT_ms) { (void)dT_ms; }

#endif
