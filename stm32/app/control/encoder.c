#include "encoder.h"
#include <string.h>

// ENC_PPR = 11 lines * 4 (quadrature) = 44 counts per motor-shaft rev
#define kEncoderCpr         44
#define kSpeedWindowMs   10    // 10 samples @1 kHz
// RPM = sum / CPR * (60*1000 / WINDOW_MS)
//     = sum * (60000 / (44 * 10)) = sum * 6000/44
#define kRpmScale   (60000.0f / ((float)kEncoderCpr * (float)kSpeedWindowMs))

void encoder_setup(Encoder *e, TIM_HandleTypeDef *htim)
{
    memset(e, 0, sizeof(Encoder));
    e->htim     = htim;
    e->cnt_prev = (int16_t)htim->Instance->CNT;
    HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL);
}

void encoder_tick(Encoder *e)
{
    int16_t cnt_now = (int16_t)__HAL_TIM_GET_COUNTER(e->htim);
    e->delta = cnt_now - e->cnt_prev;
    e->cnt_prev = cnt_now;

    // Sliding window
    e->win_sum -= e->window[e->win_idx];
    e->win_sum += e->delta;
    e->window[e->win_idx] = e->delta;
    e->win_idx = (e->win_idx + 1) % kSpeedWindowMs;

    // Wheel-shaft RPM
    e->rpm = (float)e->win_sum * kRpmScale;
    // Wheel linear speed (mm/s): motor_rpm * circumference / (60 * gear_ratio)
    e->speed_mms = e->rpm * kWheelCircumferenceMm / (60.0f * (float)kGearRatio);
}

float encoder_rpm(const Encoder *e)
{
    return e->rpm;
}

float encoder_speed_mms(const Encoder *e)
{
    return e->speed_mms;
}

int32_t encoder_delta_sum(const Encoder *e)
{
    return e->win_sum;
}

void encoder_clear(Encoder *e)
{
    e->win_sum = 0;
    e->win_idx = 0;
    e->rpm = 0.0f;
    memset(e->window, 0, sizeof(e->window));
    e->cnt_prev = (int16_t)e->htim->Instance->CNT;
}
