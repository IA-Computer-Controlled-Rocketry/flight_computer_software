#ifndef BMP581_H
#define BMP581_H

/*
 * Setup needed in STM32CubeMX before using this driver:
 *
 * 1. Enable an I2C peripheral and select the SCL/SDA pins that match the
 *    flight-computer schematic.
 * 2. Generate code so CubeMX creates an I2C handle such as hi2c1.
 * 3. Add Custom_Drivers to the STM32CubeIDE source and include paths.
 *
 * Example after MX_I2C1_Init():
 *   BMP581_t barometer;
 *   BMP581_Init(&barometer, &hi2c1, BMP581_I2C_ADDRESS_LOW);
 *   BMP581_Start10Hz(&barometer);
 */
#include "main.h"
#include <stdint.h>

#ifndef HAL_I2C_MODULE_ENABLED
#error "I2C is not enabled. Enable an I2C peripheral in STM32CubeMX, then regenerate code."
#endif

/* BMP581 7-bit I2C addresses. The driver shifts these for STM32 HAL. */
#define BMP581_I2C_ADDRESS_LOW   0x46U
#define BMP581_I2C_ADDRESS_HIGH  0x47U

#ifndef BMP581_I2C_TIMEOUT_MS
#define BMP581_I2C_TIMEOUT_MS    5U     /* short, so a bad bus can't stall the flight loop */
#endif

typedef struct
{
    I2C_HandleTypeDef *hi2c;
    uint16_t address;
} BMP581_t;

/* Checks the sensor ID and resets the BMP581. */
HAL_StatusTypeDef BMP581_Init(BMP581_t *sensor,
                              I2C_HandleTypeDef *hi2c,
                              uint8_t i2c_address);

/* Starts temperature and pressure measurements at 10 Hz. */
HAL_StatusTypeDef BMP581_Start10Hz(BMP581_t *sensor);

/* Reports whether a new measurement is ready. ready is set to 0 or 1. */
HAL_StatusTypeDef BMP581_IsDataReady(BMP581_t *sensor, uint8_t *ready);

/* Reads the latest pressure in Pa and temperature in degrees C. */
HAL_StatusTypeDef BMP581_Read(BMP581_t *sensor,
                              float *pressure_pa,
                              float *temperature_c);

#endif
