#pragma once

/*
 * Servo.h
 * Hobby servo PWM: give it an angle in degrees, it sets the pulse width.
 *
 * Setup needed (CubeMX / .ioc):
 *    TIM3 with a 1 us tick: Prescaler = 84-1 (TIM3 runs at 84 MHz), Period = 5000-1 (200 Hz)
 *    PB0 = TIM3_CH3 (gimbal X servo), PB1 = TIM3_CH4 (gimbal Y servo),
 *    PB5 = TIM3_CH2 (gimbal release servo, Sai Yajwin and Rutvik)
 *
 * Servo: ProModeler DS150CLHV. From the spec chart on promodeler.com/DS150CLHV:
 *    PWM up to 330 Hz, neutral 1520 us, 1000-2000 us = 90 deg of travel,
 *    800-2200 us = 150 deg (mechanical limit).
 * We run 200 Hz: well inside the rating and at most 5 ms of delay.
 * All three channels share TIM3, so they share that frame rate. If the release
 * servo is an analog type it needs 50 Hz: move it to another timer first.
 */

#include "main.h"

#ifndef HAL_TIM_MODULE_ENABLED
#error "Timers are not enabled. Turn on TIM3 PWM in CubeMX (see the setup notes at the top of Servo.h)"
#endif

// --- Settings, one set per gimbal servo. Measure these on the real gimbal.
#define SERVO_X_CENTER_US           1520.0f     // us, pulse that points the motor straight
#define SERVO_X_US_PER_DEG          11.11f      // us per degree of SERVO travel (1000 us / 90 deg)
#define SERVO_X_DIRECTION           1.0f        // +1 or -1
#define SERVO_X_DEG_PER_GIMBAL_DEG  1.0f        // linkage ratio. PLACEHOLDER, measure it
#define SERVO_Y_CENTER_US           1520.0f
#define SERVO_Y_US_PER_DEG          11.11f
#define SERVO_Y_DIRECTION           1.0f
#define SERVO_Y_DEG_PER_GIMBAL_DEG  1.0f
#define SERVO_MIN_US                1000.0f     // never command past these
#define SERVO_MAX_US                2000.0f

typedef struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel;
    float center_us;
    float us_per_deg;
    float direction;
    float min_us;
    float max_us;
} Servo_t;

// Puts the servo at centre, then starts the PWM
HAL_StatusTypeDef Servo_Start(const Servo_t *servo);

// Angle from centre in degrees
void Servo_Write(const Servo_t *servo, float angle_deg);
