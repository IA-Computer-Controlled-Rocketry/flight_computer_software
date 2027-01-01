#pragma once

/*
 * Sensors.h
 * Reads the IMU (LSM6DS3TR) and the barometer (BMP581), both on I2C1, and restarts
 * them if they stop answering.
 */

#include "main.h"

// --- IMU mounting. VERIFY ON THE BENCH BEFORE FLIGHT.
//     Rocket axes: Z toward the nose, X and Y are the two gimbal axes.
//     For each rocket axis: which chip axis (0 = x, 1 = y, 2 = z) and its sign.
#define IMU_X_FROM              0
#define IMU_X_SIGN              1.0f
#define IMU_Y_FROM              1
#define IMU_Y_SIGN              1.0f
#define IMU_Z_FROM              2
#define IMU_Z_SIGN              1.0f

typedef struct {
    int imu_ok;                 // 1 = accel and gyro are fresh this loop
    float accel_g[3];           // rocket axes, +1 g on Z when standing on the pad
    float gyro_dps[3];
    int baro_ok;                // 1 = had a sample in the last half second
    int baro_new;               // 1 = pressure and altitude are new this loop
    float pressure_pa;
    float temperature_c;
    float pad_pressure_pa;      // 0 until the first sample on the pad
    float altitude_m;           // above the pad
} Sensors_t;

// Starts both sensors and zeroes the gyro, so keep the rocket still. A missing one is not fatal.
void Sensors_Init(Sensors_t *sensors, I2C_HandleTypeDef *i2c);

// Call every loop. While on_pad is 1 the altitude zero follows the weather.
void Sensors_Read(Sensors_t *sensors, int on_pad);

// Restarts a sensor that stopped working, at most every 2 s. Can block for over 100 ms,
// so never call it while steering.
void Sensors_RestartBroken(const Sensors_t *sensors);

// Frees SDA if a sensor was cut off in the middle of a reply. Call before HAL_I2C_Init().
void Sensors_FreeBus(void);
