#include "BMP581.h"

#define BMP581_REG_CHIP_ID       0x01U
#define BMP581_REG_INT_SOURCE    0x15U
#define BMP581_REG_TEMP_DATA     0x1DU
#define BMP581_REG_INT_STATUS    0x27U
#define BMP581_REG_OSR_CONFIG    0x36U
#define BMP581_REG_ODR_CONFIG    0x37U
#define BMP581_REG_COMMAND       0x7EU

#define BMP581_CHIP_ID           0x50U
#define BMP581_CHIP_ID_ALT       0x51U
#define BMP581_SOFT_RESET        0xB6U
#define BMP581_DATA_READY_MASK   0x01U

/* Pressure enabled, pressure oversampling 16x, temperature oversampling 1x. */
#define BMP581_OSR_10HZ          0x60U
/* Deep standby disabled, 10 Hz output data rate, standby mode. */
#define BMP581_STANDBY_10HZ      0xDCU
/* Deep standby disabled, 10 Hz output data rate, normal mode. */
#define BMP581_NORMAL_10HZ       0xDDU

static uint8_t BMP581_IsValid(const BMP581_t *sensor)
{
    if (sensor == 0 || sensor->hi2c == 0)
    {
        return 0U;
    }

    return (sensor->address == ((uint16_t)BMP581_I2C_ADDRESS_LOW << 1U) ||
            sensor->address == ((uint16_t)BMP581_I2C_ADDRESS_HIGH << 1U)) ? 1U : 0U;
}

static HAL_StatusTypeDef BMP581_ReadRegister(BMP581_t *sensor,
                                             uint8_t reg,
                                             uint8_t *data,
                                             uint16_t length)
{
    if (BMP581_IsValid(sensor) == 0U || data == 0)
    {
        return HAL_ERROR;
    }

    return HAL_I2C_Mem_Read(sensor->hi2c,
                            sensor->address,
                            reg,
                            I2C_MEMADD_SIZE_8BIT,
                            data,
                            length,
                            BMP581_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef BMP581_WriteRegister(BMP581_t *sensor,
                                              uint8_t reg,
                                              uint8_t value)
{
    if (BMP581_IsValid(sensor) == 0U)
    {
        return HAL_ERROR;
    }

    return HAL_I2C_Mem_Write(sensor->hi2c,
                             sensor->address,
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             &value,
                             1U,
                             BMP581_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef BMP581_CheckChipId(BMP581_t *sensor)
{
    uint8_t chip_id;
    HAL_StatusTypeDef status;

    status = BMP581_ReadRegister(sensor, BMP581_REG_CHIP_ID, &chip_id, 1U);
    if (status != HAL_OK)
    {
        return status;
    }

    return (chip_id == BMP581_CHIP_ID || chip_id == BMP581_CHIP_ID_ALT) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef BMP581_Init(BMP581_t *sensor,
                              I2C_HandleTypeDef *hi2c,
                              uint8_t i2c_address)
{
    HAL_StatusTypeDef status;

    if (sensor == 0 || hi2c == 0 ||
        (i2c_address != BMP581_I2C_ADDRESS_LOW && i2c_address != BMP581_I2C_ADDRESS_HIGH))
    {
        return HAL_ERROR;
    }

    sensor->hi2c = hi2c;
    /* STM32 HAL expects the 7-bit I2C address shifted left by one bit. */
    sensor->address = (uint16_t)i2c_address << 1U;

    /* The BMP581 needs 2 ms after power-up before its first communication. */
    HAL_Delay(2U);
    status = BMP581_CheckChipId(sensor);
    if (status != HAL_OK)
    {
        return status;
    }

    status = BMP581_WriteRegister(sensor, BMP581_REG_COMMAND, BMP581_SOFT_RESET);
    if (status != HAL_OK)
    {
        return status;
    }

    /* The BMP581 datasheet specifies 2 ms after a soft reset. */
    HAL_Delay(2U);
    return BMP581_CheckChipId(sensor);
}

HAL_StatusTypeDef BMP581_Start10Hz(BMP581_t *sensor)
{
    HAL_StatusTypeDef status;

    /* Settings can only be changed while the sensor is in standby mode. */
    status = BMP581_WriteRegister(sensor, BMP581_REG_ODR_CONFIG, BMP581_STANDBY_10HZ);
    if (status != HAL_OK)
    {
        return status;
    }

    /* The datasheet asks for 2.5 ms in standby before changing modes again. */
    HAL_Delay(3U);

    status = BMP581_WriteRegister(sensor, BMP581_REG_OSR_CONFIG, BMP581_OSR_10HZ);
    if (status != HAL_OK)
    {
        return status;
    }

    /* INT_STATUS only reports data ready if it is enabled as a source. */
    status = BMP581_WriteRegister(sensor, BMP581_REG_INT_SOURCE, BMP581_DATA_READY_MASK);
    if (status != HAL_OK)
    {
        return status;
    }

    return BMP581_WriteRegister(sensor, BMP581_REG_ODR_CONFIG, BMP581_NORMAL_10HZ);
}

HAL_StatusTypeDef BMP581_IsDataReady(BMP581_t *sensor, uint8_t *ready)
{
    uint8_t int_status;
    HAL_StatusTypeDef status;

    if (ready == 0)
    {
        return HAL_ERROR;
    }

    status = BMP581_ReadRegister(sensor, BMP581_REG_INT_STATUS, &int_status, 1U);
    if (status == HAL_OK)
    {
        *ready = ((int_status & BMP581_DATA_READY_MASK) != 0U) ? 1U : 0U;
    }

    return status;
}

HAL_StatusTypeDef BMP581_Read(BMP581_t *sensor,
                              float *pressure_pa,
                              float *temperature_c)
{
    uint8_t data[6];
    uint32_t raw_temperature;
    uint32_t raw_pressure;
    HAL_StatusTypeDef status;

    if (pressure_pa == 0 || temperature_c == 0)
    {
        return HAL_ERROR;
    }

    status = BMP581_ReadRegister(sensor, BMP581_REG_TEMP_DATA, data, sizeof(data));
    if (status != HAL_OK)
    {
        return status;
    }

    raw_temperature = (uint32_t)data[0] |
                      ((uint32_t)data[1] << 8U) |
                      ((uint32_t)data[2] << 16U);
    raw_pressure = (uint32_t)data[3] |
                   ((uint32_t)data[4] << 8U) |
                   ((uint32_t)data[5] << 16U);

    if ((raw_temperature & 0x800000U) != 0U)
    {
        raw_temperature |= 0xFF000000U;
    }

    *temperature_c = (float)(int32_t)raw_temperature / 65536.0f;
    *pressure_pa = (float)raw_pressure / 64.0f;

    return HAL_OK;
}
