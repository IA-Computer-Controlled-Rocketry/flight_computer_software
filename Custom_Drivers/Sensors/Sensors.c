#include "Sensors.h"
#include "../LSM6DS3TR/LSM6DS3TR.h"
#include "../BMP581/BMP581.h"
#include <math.h>
#include <string.h>

#define IMU_ADDRESS             0x6A    // SA0 is tied low on the board
#define IMU_TIMEOUT_MS          5       // short, so a bad bus can't stall the flight loop
#define GYRO_ZERO_SAMPLES       200     // about half a second
#define GYRO_ZERO_SPREAD        2.0f    // deg/s, readings further apart = not sitting still
#define BUS_BUSY_MAX_MS         2       // busy for longer than this = stuck
#define SENSOR_SILENT_MS        500     // no sample for this long = broken
#define RESTART_EVERY_MS        2000
#define PAD_PRESSURE_ALPHA      0.02f   // share of each new sample, ~5 s time constant at 10 Hz

// We read at 100 Hz. 416 Hz makes the chip's own filters cut more motor vibration than 833 Hz.
static const LSM6DS3_Config_t imu_config = {
    .accel_odr = LSM6DS3_ODR_416, .accel_fs = LSM6DS3_XL_16G,
    .accel_lpf2 = true, .accel_lpf2_cutoff = LSM6DS3_LPF2_ODR_9,
    .gyro_odr = LSM6DS3_ODR_416, .gyro_fs = LSM6DS3_G_2000DPS,
    .int1_drdy = true
};

static I2C_HandleTypeDef *bus;
static LSM6DS3_t imu;
static BMP581_t barometer;
static uint32_t last_imu_ms;
static uint32_t last_baro_ms;
static uint32_t last_restart_ms;

void Sensors_FreeBus(void)
{
    GPIO_InitTypeDef pins = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
    pins.Pin = GPIO_PIN_6 | GPIO_PIN_7;     // SCL, SDA
    pins.Mode = GPIO_MODE_OUTPUT_OD;
    pins.Pull = GPIO_NOPULL;
    pins.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &pins);

    // 9 clocks let the sensor finish its byte, the 10th makes a stop condition
    for (int i = 0; i < 10; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        if (i == 9) {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
        }
        for (volatile int wait = 0; wait < 300; wait++) {}
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        for (volatile int wait = 0; wait < 300; wait++) {}
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
}

// A glitch (motor ignition for example) can leave the I2C peripheral stuck "busy",
// which would block both sensors for the rest of the flight. Resetting it is quick.
static int bus_ready(void)
{
    uint32_t start = HAL_GetTick();

    while (__HAL_I2C_GET_FLAG(bus, I2C_FLAG_BUSY)) {
        if (HAL_GetTick() - start >= BUS_BUSY_MAX_MS) {
            HAL_I2C_Init(bus);
            return !__HAL_I2C_GET_FLAG(bus, I2C_FLAG_BUSY);
        }
    }
    return 1;
}

static int start_imu(void)
{
    float gyro_zero[3];

    // Init clears the gyro zero, keep the one from power-up
    memcpy(gyro_zero, imu.gyro_bias, sizeof(gyro_zero));
    int ok = LSM6DS3_Init(&imu, bus, IMU_ADDRESS, &imu_config) == LSM6DS3_OK;
    memcpy(imu.gyro_bias, gyro_zero, sizeof(gyro_zero));
    imu.timeout_ms = IMU_TIMEOUT_MS;
    return ok;
}

static int start_barometer(void)
{
    return (BMP581_Init(&barometer, bus, BMP581_I2C_ADDRESS_LOW) == HAL_OK
            || BMP581_Init(&barometer, bus, BMP581_I2C_ADDRESS_HIGH) == HAL_OK)
        && BMP581_Start10Hz(&barometer) == HAL_OK;
}

void Sensors_Init(Sensors_t *sensors, I2C_HandleTypeDef *i2c)
{
    memset(sensors, 0, sizeof(*sensors));
    bus = i2c;
    if (start_imu()) {
        LSM6DS3_CalibrateGyro(&imu, GYRO_ZERO_SAMPLES, GYRO_ZERO_SPREAD);  // stays 0 if moving
    }
    start_barometer();
    last_imu_ms = last_baro_ms = last_restart_ms = HAL_GetTick();
}

static void read_imu(Sensors_t *sensors)
{
    LSM6DS3_Data_t sample;
    bool accel_new = false;
    bool gyro_new = false;

    // Only a NEW sample counts, so old values are never mistaken for fresh ones
    sensors->imu_ok = bus_ready()
        && LSM6DS3_DataReady(&imu, &accel_new, &gyro_new) == LSM6DS3_OK && accel_new && gyro_new
        && LSM6DS3_ReadData(&imu, &sample) == LSM6DS3_OK;
    if (!sensors->imu_ok) {
        return;
    }
    last_imu_ms = HAL_GetTick();

    const float accel[3] = { sample.ax, sample.ay, sample.az };
    const float gyro[3] = { sample.gx, sample.gy, sample.gz };
    sensors->accel_g[0] = IMU_X_SIGN * accel[IMU_X_FROM];
    sensors->accel_g[1] = IMU_Y_SIGN * accel[IMU_Y_FROM];
    sensors->accel_g[2] = IMU_Z_SIGN * accel[IMU_Z_FROM];
    sensors->gyro_dps[0] = IMU_X_SIGN * gyro[IMU_X_FROM];
    sensors->gyro_dps[1] = IMU_Y_SIGN * gyro[IMU_Y_FROM];
    sensors->gyro_dps[2] = IMU_Z_SIGN * gyro[IMU_Z_FROM];
}

static void read_barometer(Sensors_t *sensors, int on_pad)
{
    uint8_t ready = 0;
    float pressure;
    float temperature;

    sensors->baro_new = 0;
    // the BMP581 measures 30 to 125 kPa, anything else is a bad reading
    if (bus_ready() && BMP581_IsDataReady(&barometer, &ready) == HAL_OK && ready
            && BMP581_Read(&barometer, &pressure, &temperature) == HAL_OK
            && pressure > 30000.0f && pressure < 125000.0f) {
        last_baro_ms = HAL_GetTick();
        sensors->pressure_pa = pressure;
        sensors->temperature_c = temperature;

        if (on_pad && sensors->pad_pressure_pa == 0.0f) {
            sensors->pad_pressure_pa = pressure;
        } else if (on_pad) {
            sensors->pad_pressure_pa += PAD_PRESSURE_ALPHA * (pressure - sensors->pad_pressure_pa);
        }
        if (sensors->pad_pressure_pa > 0.0f) {      // no altitude without a zero from the pad
            sensors->altitude_m = 44330.0f * (1.0f - powf(pressure / sensors->pad_pressure_pa, 0.190295f));
            sensors->baro_new = 1;
        }
    }
    sensors->baro_ok = sensors->pressure_pa > 0.0f && HAL_GetTick() - last_baro_ms < SENSOR_SILENT_MS;
}

void Sensors_Read(Sensors_t *sensors, int on_pad)
{
    read_imu(sensors);
    read_barometer(sensors, on_pad);
}

void Sensors_RestartBroken(const Sensors_t *sensors)
{
    uint32_t now = HAL_GetTick();
    int imu_broken = now - last_imu_ms >= SENSOR_SILENT_MS;

    if ((!imu_broken && sensors->baro_ok) || now - last_restart_ms < RESTART_EVERY_MS) {
        return;
    }
    HAL_I2C_DeInit(bus);
    Sensors_FreeBus();
    HAL_I2C_Init(bus);          // also gives the pins back to I2C
    if (bus_ready()) {
        if (imu_broken) {
            start_imu();
        }
        if (!sensors->baro_ok) {
            start_barometer();
        }
    }
    last_restart_ms = HAL_GetTick();
}
