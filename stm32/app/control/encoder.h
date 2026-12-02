#ifndef __ENCODER_H__
#define __ENCODER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "bsp_tim.h"
#include "wheel_calib.h"

typedef struct {
    TIM_HandleTypeDef *htim;
    int16_t  delta;             // raw delta this tick
    int16_t  window[10];       // 10 ms sliding window
    int32_t win_sum;               // windowed delta sum
    int16_t  cnt_prev;          // last CNT snapshot
    uint8_t win_idx;               // ring buffer write index
    float    rpm;               // motor-shaft RPM (filtered)
    float    speed_mms;       // wheel linear speed (mm/s)
} Encoder;

void    encoder_setup(Encoder *e, TIM_HandleTypeDef *htim);
void    encoder_tick(Encoder *e);      // call every 1 ms
float   encoder_rpm(const Encoder *e);
float   encoder_speed_mms(const Encoder *e);
int32_t encoder_delta_sum(const Encoder *e);
void    encoder_clear(Encoder *e);

#ifdef __cplusplus
}
#endif

#endif /* __ENCODER_H__ */
