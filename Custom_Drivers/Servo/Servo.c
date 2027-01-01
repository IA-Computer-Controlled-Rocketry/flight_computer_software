#include "Servo.h"
#include <math.h>

void Servo_Write(const Servo_t *servo, float angle_deg)
{
    float pulse_us = servo->center_us + servo->direction * angle_deg * servo->us_per_deg;

    if (isnan(pulse_us)) {
        pulse_us = servo->center_us;
    }
    pulse_us = fminf(fmaxf(pulse_us, servo->min_us), servo->max_us);
    // 1 timer count = 1 us
    __HAL_TIM_SET_COMPARE(servo->timer, servo->channel, (uint32_t)(pulse_us + 0.5f));
}

HAL_StatusTypeDef Servo_Start(const Servo_t *servo)
{
    Servo_Write(servo, 0.0f);
    return HAL_TIM_PWM_Start(servo->timer, servo->channel);
}
