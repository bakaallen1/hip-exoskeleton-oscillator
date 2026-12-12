#include "HipExoAssistUi.h"

#include "Device_FDCAN.h"
#include "User_Data.h"

#include <string.h>

#define ASSIST_UI_LEVEL_COUNT             4U
#define ASSIST_UI_MOTOR_MODE_COMFORT      0U
#define ASSIST_UI_SEND_INTERVAL_MS       30U
#define ASSIST_UI_BOOT_OFF_RETRIES        5U
#define ASSIST_UI_BOOT_OFF_INTERVAL_MS    1000U
#define ASSIST_UI_MAIN_LED_OFF             0U
#define ASSIST_UI_MAIN_LED_BLINK           1U
#define ASSIST_UI_MAIN_LED_ON              2U
#define ASSIST_UI_UNKNOWN_U8            0xFFU

static float assist_ui_scale(const HipExoAssistUi_Handle *handle,
                             uint8_t level)
{
    if ((level < 1U) || (level > ASSIST_UI_LEVEL_COUNT))
    {
        level = 1U;
    }
    return handle->config.level_scale[level - 1U];
}

static uint8_t assist_ui_level_from_setting(uint16_t setting)
{
    switch (setting)
    {
        case 25U:  return 1U;
        case 50U:  return 2U;
        case 75U:  return 3U;
        case 100U: return 4U;
        default:   return 0U;
    }
}

static void assist_ui_set_main_led(HipExoAssistUi_Handle *handle,
                                   uint8_t desired_state)
{
    if (desired_state == handle->main_led_state)
    {
        return;
    }

    if (desired_state == ASSIST_UI_MAIN_LED_ON)
    {
        (void)User_LED_On();
    }
    else if (desired_state == ASSIST_UI_MAIN_LED_BLINK)
    {
        (void)User_LED_Blink_Time_Set(250U);
        (void)User_LED_Blink();
    }
    else
    {
        (void)User_LED_Off();
    }
    handle->main_led_state = desired_state;
}

static void assist_ui_observe_level(HipExoAssistUi_Handle *handle)
{
    const uint16_t left_setting = fdcan_get_left_motor_sys_torque();
    const uint16_t right_setting = fdcan_get_right_motor_sys_torque();
    uint8_t level;

    if ((handle->state != HIP_EXO_ASSIST_UI_ON_READY) ||
        (left_setting != right_setting))
    {
        return;
    }

    level = assist_ui_level_from_setting(left_setting);
    if ((level != 0U) && (level != handle->level))
    {
        handle->level = level;
        handle->level_scale = assist_ui_scale(handle, level);
        handle->level_change_count++;
    }
}

void HipExoAssistUi_Init(HipExoAssistUi_Handle *handle,
                         const HipExoAssistUi_Config *config)
{
    if ((handle == 0) || (config == 0))
    {
        return;
    }

    memset(handle, 0, sizeof(*handle));
    handle->config = *config;
    handle->level = config->default_level;
    if ((handle->level < 1U) || (handle->level > ASSIST_UI_LEVEL_COUNT))
    {
        handle->level = 1U;
    }
    handle->level_scale = assist_ui_scale(handle, handle->level);
    handle->state = HIP_EXO_ASSIST_UI_OFF_LEFT;
    handle->boot_off_retries = ASSIST_UI_BOOT_OFF_RETRIES;
    handle->effective_on = ASSIST_UI_UNKNOWN_U8;
    handle->main_led_state = ASSIST_UI_UNKNOWN_U8;
    assist_ui_set_main_led(handle, ASSIST_UI_MAIN_LED_OFF);
}

/* 电驱原生双击修改sys_torque：25/50/75/100对应1~4颗灯。
 * 这里只同步左右显示、将单击造成的模式变化纠回COMFORT蓝色，
 * 并把已确认的档位更新为正常助力倍率。 */
void HipExoAssistUi_Service(HipExoAssistUi_Handle *handle,
                            const HipExoAssistUi_Input *input)
{
    uint8_t desired_led;
    int32_t send_result = -1;

    if ((handle == 0) || (input == 0))
    {
        return;
    }

    if (input->assist_enabled != handle->effective_on)
    {
        handle->effective_on = input->assist_enabled;
        if (input->assist_enabled != 0U)
        {
            /* 首次开启后取消补发，后续关机沿用原流程。 */
            handle->boot_off_retries = 0U;
        }
        handle->prepared = 0U;
        handle->state = (input->assist_enabled != 0U) ?
            HIP_EXO_ASSIST_UI_ON_BRIGHT_LEFT : HIP_EXO_ASSIST_UI_OFF_LEFT;
    }

    if (input->motor_feedback_ready == 0U)
    {
        handle->feedback_online = 0U;
        handle->prepared = 0U;
    }
    else if (handle->feedback_online == 0U)
    {
        handle->feedback_online = 1U;
        handle->prepared = 0U;
        handle->state = (input->assist_enabled != 0U) ?
            HIP_EXO_ASSIST_UI_ON_BRIGHT_LEFT : HIP_EXO_ASSIST_UI_OFF_LEFT;
    }

    desired_led = (input->assist_enabled == 0U) ? ASSIST_UI_MAIN_LED_OFF :
        (((input->zero_calibrated != 0U) &&
          (input->motor_enabled != 0U) &&
          (handle->state == HIP_EXO_ASSIST_UI_ON_READY)) ?
         ASSIST_UI_MAIN_LED_ON : ASSIST_UI_MAIN_LED_BLINK);
    assist_ui_set_main_led(handle, desired_led);
    assist_ui_observe_level(handle);

    if ((input->allow_can_send == 0U) ||
        (input->motor_feedback_ready == 0U) ||
        ((input->now_ms - handle->last_send_tick_ms) <
         ASSIST_UI_SEND_INTERVAL_MS))
    {
        return;
    }

    switch (handle->state)
    {
        case HIP_EXO_ASSIST_UI_OFF_IDLE:
            /* 电驱初始化可能覆盖早期亮度设置，按上次右侧发送时间限次补发。 */
            if ((handle->boot_off_retries > 0U) &&
                ((input->now_ms - handle->last_send_tick_ms) >=
                 ASSIST_UI_BOOT_OFF_INTERVAL_MS))
            {
                handle->boot_off_retries--;
                handle->state = HIP_EXO_ASSIST_UI_OFF_LEFT;
            }
            break;

        case HIP_EXO_ASSIST_UI_OFF_LEFT:
            send_result = User_Motor_SetBrightnessNoWait(USER_MOTOR_LEFT, 0U);
            if (send_result >= 0)
            {
                handle->state = HIP_EXO_ASSIST_UI_OFF_RIGHT;
            }
            break;

        case HIP_EXO_ASSIST_UI_OFF_RIGHT:
            send_result = User_Motor_SetBrightnessNoWait(USER_MOTOR_RIGHT, 0U);
            if (send_result >= 0)
            {
                handle->state = HIP_EXO_ASSIST_UI_OFF_IDLE;
            }
            break;

        case HIP_EXO_ASSIST_UI_ON_BRIGHT_LEFT:
            send_result = User_Motor_SetBrightnessNoWait(
                USER_MOTOR_LEFT, handle->config.motor_led_brightness);
            if (send_result >= 0)
            {
                handle->state = HIP_EXO_ASSIST_UI_ON_BRIGHT_RIGHT;
            }
            break;

        case HIP_EXO_ASSIST_UI_ON_BRIGHT_RIGHT:
            send_result = User_Motor_SetBrightnessNoWait(
                USER_MOTOR_RIGHT, handle->config.motor_led_brightness);
            if (send_result >= 0)
            {
                if (handle->calibration_completed != 0U)
                {
                    handle->prepared = 1U;
                    handle->state = HIP_EXO_ASSIST_UI_ON_LEVEL_LEFT;
                }
                else
                {
                    handle->state = HIP_EXO_ASSIST_UI_ON_CALIB_LEFT;
                }
            }
            break;

        case HIP_EXO_ASSIST_UI_ON_CALIB_LEFT:
            send_result = User_Motor_StartCalibrationLightNoWait(USER_MOTOR_LEFT);
            if (send_result >= 0)
            {
                handle->state = HIP_EXO_ASSIST_UI_ON_CALIB_RIGHT;
            }
            break;

        case HIP_EXO_ASSIST_UI_ON_CALIB_RIGHT:
            send_result = User_Motor_StartCalibrationLightNoWait(USER_MOTOR_RIGHT);
            if (send_result >= 0)
            {
                handle->prepared = 1U;
                handle->ready_tick_ms = input->now_ms +
                    handle->config.first_light_ready_delay_ms;
                handle->state = HIP_EXO_ASSIST_UI_ON_CALIB_WAIT;
            }
            break;

        case HIP_EXO_ASSIST_UI_ON_CALIB_WAIT:
            if ((int32_t)(input->now_ms - handle->ready_tick_ms) >= 0)
            {
                handle->calibration_completed = 1U;
                handle->state = HIP_EXO_ASSIST_UI_ON_LEVEL_LEFT;
            }
            break;

        case HIP_EXO_ASSIST_UI_ON_LEVEL_LEFT:
            send_result = User_Motor_SetSysTorqueNoWait(
                USER_MOTOR_LEFT, (uint8_t)(25U * handle->level));
            if (send_result >= 0)
            {
                handle->state = HIP_EXO_ASSIST_UI_ON_LEVEL_RIGHT;
            }
            break;

        case HIP_EXO_ASSIST_UI_ON_LEVEL_RIGHT:
            send_result = User_Motor_SetSysTorqueNoWait(
                USER_MOTOR_RIGHT, (uint8_t)(25U * handle->level));
            if (send_result >= 0)
            {
                handle->state = HIP_EXO_ASSIST_UI_ON_MODE_LEFT;
            }
            break;

        case HIP_EXO_ASSIST_UI_ON_MODE_LEFT:
            send_result = User_Motor_SetSysModeNoWait(
                USER_MOTOR_LEFT, ASSIST_UI_MOTOR_MODE_COMFORT);
            if (send_result >= 0)
            {
                handle->state = HIP_EXO_ASSIST_UI_ON_MODE_RIGHT;
            }
            break;

        case HIP_EXO_ASSIST_UI_ON_MODE_RIGHT:
            send_result = User_Motor_SetSysModeNoWait(
                USER_MOTOR_RIGHT, ASSIST_UI_MOTOR_MODE_COMFORT);
            if (send_result >= 0)
            {
                handle->state = HIP_EXO_ASSIST_UI_ON_LEVEL_VERIFY;
            }
            break;

        case HIP_EXO_ASSIST_UI_ON_LEVEL_VERIFY:
        {
            const uint16_t target = (uint16_t)(25U * handle->level);
            if ((fdcan_get_left_motor_sys_torque() == target) &&
                (fdcan_get_right_motor_sys_torque() == target) &&
                (fdcan_get_sysmode() == ASSIST_UI_MOTOR_MODE_COMFORT) &&
                (fdcan_get_sysmode_r() == ASSIST_UI_MOTOR_MODE_COMFORT))
            {
                handle->state = HIP_EXO_ASSIST_UI_ON_READY;
            }
            else
            {
                handle->state = HIP_EXO_ASSIST_UI_ON_LEVEL_LEFT;
            }
            break;
        }

        case HIP_EXO_ASSIST_UI_ON_READY:
            if (fdcan_get_sysmode() != ASSIST_UI_MOTOR_MODE_COMFORT)
            {
                send_result = User_Motor_SetSysModeNoWait(
                    USER_MOTOR_LEFT, ASSIST_UI_MOTOR_MODE_COMFORT);
            }
            else if (fdcan_get_sysmode_r() != ASSIST_UI_MOTOR_MODE_COMFORT)
            {
                send_result = User_Motor_SetSysModeNoWait(
                    USER_MOTOR_RIGHT, ASSIST_UI_MOTOR_MODE_COMFORT);
            }
            break;

        default:
            break;
    }

    if (send_result >= 0)
    {
        handle->last_send_tick_ms = input->now_ms;
    }
}
