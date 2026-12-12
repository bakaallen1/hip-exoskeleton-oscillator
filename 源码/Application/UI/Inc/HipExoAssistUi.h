#ifndef HIP_EXO_ASSIST_UI_H
#define HIP_EXO_ASSIST_UI_H

#include <stdint.h>

typedef enum
{
    HIP_EXO_ASSIST_UI_OFF_LEFT = 0,
    HIP_EXO_ASSIST_UI_OFF_RIGHT,
    HIP_EXO_ASSIST_UI_OFF_IDLE,
    HIP_EXO_ASSIST_UI_ON_BRIGHT_LEFT,
    HIP_EXO_ASSIST_UI_ON_BRIGHT_RIGHT,
    HIP_EXO_ASSIST_UI_ON_CALIB_LEFT,
    HIP_EXO_ASSIST_UI_ON_CALIB_RIGHT,
    HIP_EXO_ASSIST_UI_ON_CALIB_WAIT,
    HIP_EXO_ASSIST_UI_ON_MODE_LEFT,
    HIP_EXO_ASSIST_UI_ON_MODE_RIGHT,
    HIP_EXO_ASSIST_UI_ON_LEVEL_LEFT,
    HIP_EXO_ASSIST_UI_ON_LEVEL_RIGHT,
    HIP_EXO_ASSIST_UI_ON_LEVEL_VERIFY,
    HIP_EXO_ASSIST_UI_ON_READY
} HipExoAssistUi_State;

typedef struct
{
    uint8_t default_level;
    uint8_t motor_led_brightness;
    uint32_t first_light_ready_delay_ms;
    float level_scale[4];
} HipExoAssistUi_Config;

typedef struct
{
    uint32_t now_ms;
    uint8_t allow_can_send;
    uint8_t assist_enabled;
    uint8_t zero_calibrated;
    uint8_t motor_enabled;
    uint8_t motor_feedback_ready;
} HipExoAssistUi_Input;

typedef struct
{
    HipExoAssistUi_Config config;
    HipExoAssistUi_State state;
    uint8_t level;
    float level_scale;
    uint32_t level_change_count;
    uint8_t prepared;
    uint8_t calibration_completed;
    uint8_t effective_on;
    uint8_t main_led_state;
    uint8_t feedback_online;
    uint8_t boot_off_retries;
    uint32_t ready_tick_ms;
    uint32_t last_send_tick_ms;
} HipExoAssistUi_Handle;

void HipExoAssistUi_Init(HipExoAssistUi_Handle *handle,
                         const HipExoAssistUi_Config *config);
void HipExoAssistUi_Service(HipExoAssistUi_Handle *handle,
                            const HipExoAssistUi_Input *input);

#endif
