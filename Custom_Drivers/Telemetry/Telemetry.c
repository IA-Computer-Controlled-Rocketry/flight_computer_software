#include "Telemetry.h"
#include <math.h>
#include <string.h>

#define MESSAGE_TELEMETRY   0x01
#define MESSAGE_COMMAND     0x02
#define RX_SIZE             128     // must be a power of 2. Holds 11 ms of nonstop data

static UART_HandleTypeDef *radio_uart;
static uint8_t tx_frame[TELEMETRY_FRAME_SIZE];
static uint8_t rx_byte;

// Ring buffer: only the interrupt moves rx_head, only the main loop moves rx_tail
static volatile uint8_t rx_ring[RX_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;

// CRC-16/CCITT-FALSE
static uint16_t crc16(const uint8_t *data, int length)
{
    uint16_t crc = 0xFFFF;

    for (int i = 0; i < length; i++) {
        crc ^= (uint16_t)(data[i] << 8);
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

// ---------------------------------------------------------------- sending

// Writes "size" bytes of value, low byte first, and returns the next free position
static uint8_t *put(uint8_t *out, uint32_t value, int size)
{
    for (int i = 0; i < size; i++) {
        *out++ = (uint8_t)(value >> (8 * i));
    }
    return out;
}

// Scales to an integer, holding at the limit instead of wrapping around
static uint8_t *put_scaled(uint8_t *out, float value, float scale, int size)
{
    float limit = size == 2 ? 32767.0f : 2.0e9f;
    float result = isnan(value) ? 0.0f : fminf(fmaxf(value * scale, -limit), limit);

    return put(out, (uint32_t)(int32_t)lroundf(result), size);
}

void Telemetry_Send(const Telemetry_t *t)
{
    static uint16_t sequence;
    uint8_t *out = tx_frame;

    if (radio_uart->gState != HAL_UART_STATE_READY) {
        return;
    }
    *out++ = 0xAA;
    *out++ = 0x55;
    *out++ = MESSAGE_TELEMETRY;
    *out++ = TELEMETRY_FRAME_SIZE - 6;
    out = put(out, sequence++, 2);
    out = put(out, t->time_ms, 4);
    *out++ = t->state;
    *out++ = t->flags;
    for (int i = 0; i < 3; i++) {
        out = put_scaled(out, t->accel_g[i], 1000.0f, 2);
    }
    for (int i = 0; i < 3; i++) {
        out = put_scaled(out, t->gyro_dps[i], 10.0f, 2);
    }
    out = put_scaled(out, t->altitude_m, 100.0f, 4);
    out = put_scaled(out, t->pressure_pa, 1.0f, 4);
    out = put_scaled(out, t->temperature_c, 100.0f, 2);
    for (int i = 0; i < 2; i++) {
        out = put_scaled(out, t->tilt_deg[i], 100.0f, 2);
    }
    for (int i = 0; i < 2; i++) {
        out = put_scaled(out, t->gimbal_deg[i], 100.0f, 2);
    }
    *out++ = t->command_id;
    *out++ = t->command_result;
    put(out, crc16(tx_frame + 2, TELEMETRY_FRAME_SIZE - 4), 2);

    HAL_UART_Transmit_IT(radio_uart, tx_frame, sizeof(tx_frame));
}

// -------------------------------------------------------------- receiving

static void listen(void)
{
    // returns HAL_BUSY if already listening, which is fine
    HAL_UART_Receive_IT(radio_uart, &rx_byte, 1);
}

void Telemetry_Init(UART_HandleTypeDef *uart)
{
    radio_uart = uart;
    listen();
}

// Called by the HAL for every received byte
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != radio_uart) {
        return;
    }
    uint16_t next = (rx_head + 1) & (RX_SIZE - 1);
    if (next != rx_tail) {          // full: drop the byte, the radio will repeat
        rx_ring[rx_head] = rx_byte;
        rx_head = next;
    }
    listen();
}

// Overrun stops reception in the HAL, so clear the error and start again
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != radio_uart) {
        return;
    }
    __HAL_UART_CLEAR_OREFLAG(huart);    // also clears framing and noise flags
    listen();
}

int Telemetry_GetCommand(uint8_t *command_id, uint8_t *command)
{
    static uint8_t last[COMMAND_FRAME_SIZE];

    listen();       // safety net in case a restart was ever missed

    while (rx_tail != rx_head) {
        // Check the last 10 bytes every time, so garbage can never hide a good frame
        memmove(last, last + 1, COMMAND_FRAME_SIZE - 1);
        last[COMMAND_FRAME_SIZE - 1] = rx_ring[rx_tail];
        rx_tail = (rx_tail + 1) & (RX_SIZE - 1);

        if (last[0] == 0xAA && last[1] == 0x55 && last[2] == MESSAGE_COMMAND && last[3] == 4
                && crc16(last + 2, 6) == (last[8] | (last[9] << 8))
                && (last[4] | (last[5] << 8)) == ROCKET_ID) {
            *command_id = last[6];
            *command = last[7];
            return 1;
        }
    }
    return 0;
}
