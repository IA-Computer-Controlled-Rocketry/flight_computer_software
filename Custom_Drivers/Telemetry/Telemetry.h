#pragma once

/*
 * Telemetry.h
 * The UART link to the Heltec radio board: telemetry out, arm/disarm commands in.
 * Never blocks. The packet format is PROTOCOL.md in the ground-station-code repo.
 *
 * Setup needed (CubeMX / .ioc):
 *    USART2, Asynchronous, 115200 8N1, PA2 = TX, PA3 = RX,
 *    with the "USART2 global interrupt" turned on in the NVIC tab.
 */

#include "main.h"

#define TELEMETRY_FRAME_SIZE    46      // 2 sync + type + length + 40 payload + 2 CRC
#define COMMAND_FRAME_SIZE      10      // 2 sync + type + length + 4 payload + 2 CRC
#define ROCKET_ID               0xCC01

// Commands and results
#define COMMAND_ARM             1
#define COMMAND_DISARM          2
#define RESULT_ACCEPTED         1
#define RESULT_REFUSED          2
#define RESULT_UNKNOWN          3

// Flag bits
#define FLAG_ARMED              0x01
#define FLAG_IMU_OK             0x02
#define FLAG_BARO_OK            0x04
#define FLAG_FLASH_OK           0x08
#define FLAG_LOGGING            0x10
#define FLAG_GIMBAL_AT_LIMIT    0x20
#define FLAG_TILT_PLACEHOLDER   0x40

typedef struct {
    uint32_t time_ms;
    uint8_t state;
    uint8_t flags;
    float accel_g[3];
    float gyro_dps[3];
    float altitude_m;
    float pressure_pa;
    float temperature_c;
    float tilt_deg[2];
    float gimbal_deg[2];
    uint8_t command_id;         // the last command, and what we did with it
    uint8_t command_result;
} Telemetry_t;

// Starts listening for commands
void Telemetry_Init(UART_HandleTypeDef *uart);

// Sends in the background. If the last frame is still going out, this one is skipped.
void Telemetry_Send(const Telemetry_t *telemetry);

// Returns 1 and fills in the command if one has arrived. Call until it returns 0.
int Telemetry_GetCommand(uint8_t *command_id, uint8_t *command);
