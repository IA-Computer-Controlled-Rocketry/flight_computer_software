#ifndef BMP581_H
#define BMP581_H

#include "main.h"
#include <stdint.h>

#ifndef HAL_I2C_MODULE_ENABLED
#error "I2C is not enabled. Enable an I2C peripheral in STM32CubeMX, then regenerate code."
#endif

#define BMP581_I2C_ADDRESS_LOW   0x46U
#define BMP581_I2C_ADDRESS_HIGH  0x47U

#ifndef BMP581_I2C_TIMEOUT_MS
#define BMP581_I2C_TIMEOUT_MS    100U
#endif

typedef struct
{
    I2C_HandleTypeDef *hi2c;
    uint16_t address;
} BMP581_t;

HAL_StatusTypeDef BMP581_Init(BMP581_t *sensor,
                              I2C_HandleTypeDef *hi2c,
                              uint8_t i2c_address);

HAL_StatusTypeDef BMP581_Start10Hz(BMP581_t *sensor);

HAL_StatusTypeDef BMP581_IsDataReady(BMP581_t *sensor, uint8_t *ready);

HAL_StatusTypeDef BMP581_Read(BMP581_t *sensor,
                              float *pressure_pa,
                              float *temperature_c);

#endif
