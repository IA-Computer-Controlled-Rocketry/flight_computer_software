#pragma once

/*
 * PID.h
 * Gimbal PID for one axis, and the tilt estimate it uses.
 *
 * DO NOT FLY YET: estimate_tilt() in PID.c is a placeholder (tilt is always 0), so
 * this only damps rotation. It can't bring the rocket back upright.
 */

// PLACEHOLDER GAINS, CONTROLS MUST RETUNE: they came from an outdated simulation (1.2 kg, 20 N).
// They are ratios of angles, so the same numbers work in degrees.
#define PID_KP                  0.6533f
#define PID_KI                  0.4573f
#define PID_KD                  0.1493f
#define GIMBAL_LIMIT_DEG        5.0f    // deg either way (controls team)
#define GYRO_FILTER_HZ          30.0f   // Hz, low-pass on the rate used by the D term

// Set to 0 once the real tilt estimate is in
#define TILT_IS_PLACEHOLDER     1

typedef struct {
    float integral;             // deg * s
    float rate_filtered_dps;
} PID_t;

// Call when steering starts
void PID_Reset(PID_t *pid);

// Returns the gimbal angle in degrees that brings tilt back to 0
float PID_Update(PID_t *pid, float tilt_deg, float rate_dps, float dt_s);

// tilt_deg: X and Y, degrees from vertical
void estimate_tilt(const float gyro_dps[3], const float accel_g[3], float dt_s, float tilt_deg[2]);
