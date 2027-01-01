#include "PID.h"
#include <math.h>

// CONTROLS TEAM: the orientation estimate goes here. Inputs are in rocket axes (Z = nose).
// The accelerometer does not measure "down" while the motor burns.
void estimate_tilt(const float gyro_dps[3], const float accel_g[3], float dt_s, float tilt_deg[2])
{
    (void)gyro_dps;
    (void)accel_g;
    (void)dt_s;
    tilt_deg[0] = 0.0f;
    tilt_deg[1] = 0.0f;
}

void PID_Reset(PID_t *pid)
{
    pid->integral = 0.0f;
    pid->rate_filtered_dps = 0.0f;
}

float PID_Update(PID_t *pid, float tilt_deg, float rate_dps, float dt_s)
{
    // low-pass on the gyro rate: alpha = dt / (RC + dt)
    float rc = 1.0f / (2.0f * 3.14159265f * GYRO_FILTER_HZ);
    pid->rate_filtered_dps += dt_s / (rc + dt_s) * (rate_dps - pid->rate_filtered_dps);

    float error = 0.0f - tilt_deg;      // target is straight up
    float new_integral = pid->integral + error * dt_s;
    float p_and_d = PID_KP * error - PID_KD * pid->rate_filtered_dps;

    // Anti-windup: only keep the new integral if the output is not at the limit
    if (fabsf(p_and_d + PID_KI * new_integral) <= GIMBAL_LIMIT_DEG) {
        pid->integral = new_integral;
    }
    float output = p_and_d + PID_KI * pid->integral;

    // Minus sign: the controls team's simulation uses gimbal = -u
    return -fminf(fmaxf(output, -GIMBAL_LIMIT_DEG), GIMBAL_LIMIT_DEG);
}
