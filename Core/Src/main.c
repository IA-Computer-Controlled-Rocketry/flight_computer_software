/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include "../../Custom_Drivers/Sensors/Sensors.h"
#include "../../Custom_Drivers/PID/PID.h"
#include "../../Custom_Drivers/Servo/Servo.h"
#include "../../Custom_Drivers/Telemetry/Telemetry.h"
#include "../../Custom_Drivers/W25Q128JVSIQ/W25Q128JVSIQ.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
  PAD_IDLE = 0,
  POWERED_ASCENT = 1,
  UNPOWERED_ASCENT = 2,
  DESCENT = 3
} FlightState;

// One per loop after launch. In flash each record is followed by one byte with its length.
typedef struct {
  uint8_t type;             // 1 = flight record
  uint8_t version;          // 2 (version 1 was the longer format on the flight-full branch)
  uint8_t state;
  uint8_t flags;            // same bits as the telemetry flags
  uint32_t time_ms;
  float accel_g[3];
  float gyro_dps[3];
  float pressure_pa;
  float temperature_c;
  float altitude_m;
  float tilt_deg[2];
  float gimbal_deg[2];
} LogRecord;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LOOP_MS             10      // 100 Hz
#define TELEMETRY_EVERY     5       // loops, 20 Hz

// Acceleration is along the nose: +1 g on the pad, about 0 g or less while coasting
#define LAUNCH_ACCEL_G      2.0f    // our estimate: an F15-0 gives ~2.9 g average on 500 g
#define LAUNCH_TIME_MS      100     // above that for this long = launch
#define BURNOUT_ACCEL_G     0.5f
#define BURNOUT_TIME_MS     100     // below that for this long = burnout
#define POWERED_MAX_MS      7000    // the F15 burns 3.45 s. Backup if the IMU dies mid-burn
#define APOGEE_DROP_M       2.0f    // this far below the peak...
#define APOGEE_SAMPLES      3       // ...for this many barometer samples = falling

// A bump on the pad can look like a launch: never got high, and back to a steady 1 g
#define BUMP_MAX_ALTITUDE_M 15.0f
#define BUMP_REST_G         0.3f    // within this of 1 g
#define BUMP_REST_MS        3000

#define LOG_MAX_MS          300000  // stop logging 5 min after launch, so the chip can't fill up
#define FLASH_FAIL_LIMIT    3       // failed writes in a row before we give up on logging
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static W25Q_Handle flash = { &hspi1, FLASH_CS_GPIO_Port, FLASH_CS_Pin, 0 };
static const Servo_t servo_x = { &htim3, TIM_CHANNEL_3, SERVO_X_CENTER_US, SERVO_X_US_PER_DEG,
                                 SERVO_X_DIRECTION, SERVO_MIN_US, SERVO_MAX_US };
static const Servo_t servo_y = { &htim3, TIM_CHANNEL_4, SERVO_Y_CENTER_US, SERVO_Y_US_PER_DEG,
                                 SERVO_Y_DIRECTION, SERVO_MIN_US, SERVO_MAX_US };

static FlightState state = PAD_IDLE;
static Sensors_t sensors;
static PID_t pid_x;
static PID_t pid_y;
static float tilt_deg[2];           // X, Y
static float gimbal_deg[2];         // X, Y

static uint32_t launch_time_ms;
static uint32_t thrust_ms;          // how long the acceleration has looked like thrust,
static uint32_t coast_ms;           // like coasting,
static uint32_t rest_ms;            // and like standing still
static float peak_altitude_m;
static float last_altitude_m;
static int below_peak_count;

static int armed;                   // only a status, there is no pyro code yet
static uint8_t last_command_id;
static uint8_t last_command_result;

static int flash_ok;
static int flash_fails;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void launch(uint32_t now)
{
  state = POWERED_ASCENT;
  launch_time_ms = now;
  thrust_ms = 0;            // start fresh, so old data can't count for the next change
  coast_ms = 0;
  rest_ms = 0;
  peak_altitude_m = sensors.altitude_m;
  below_peak_count = 0;
  PID_Reset(&pid_x);
  PID_Reset(&pid_y);

  /* >>> GIMBAL RELEASE SERVO GOES HERE (Sai Yajwin and Rutvik) <<<
   * PB5 = TIM3 CH2 is configured but its PWM is NOT started.
   * After a bump that looked like a launch, this runs again for the real one. */
}

static void update_state(uint32_t now, uint32_t dt_ms)
{
  float accel_up = sensors.accel_g[2];

  if (sensors.imu_ok) {       // old data must never cause a state change
    thrust_ms = accel_up > LAUNCH_ACCEL_G ? thrust_ms + dt_ms : 0;
    coast_ms = accel_up < BURNOUT_ACCEL_G ? coast_ms + dt_ms : 0;
    rest_ms = fabsf(accel_up - 1.0f) < BUMP_REST_G ? rest_ms + dt_ms : 0;
  }

  if (sensors.baro_new) {
    // two samples in a row, so one pressure spike can't fake a peak
    peak_altitude_m = fmaxf(peak_altitude_m, fminf(sensors.altitude_m, last_altitude_m));
    last_altitude_m = sensors.altitude_m;
  }

  switch (state) {
  case PAD_IDLE:
    if (thrust_ms >= LAUNCH_TIME_MS) {
      launch(now);
    }
    break;

  case POWERED_ASCENT:
    if (coast_ms >= BURNOUT_TIME_MS || now - launch_time_ms >= POWERED_MAX_MS) {
      state = UNPOWERED_ASCENT;
    }
    break;

  case UNPOWERED_ASCENT:
    if (sensors.baro_new) {
      below_peak_count = sensors.altitude_m < peak_altitude_m - APOGEE_DROP_M ? below_peak_count + 1 : 0;
      if (below_peak_count >= APOGEE_SAMPLES) {
        state = DESCENT;
      }
    }
    break;

  case DESCENT:
    break;
  }

  // Was it only a bump? Go back to the pad, or steer if the real launch comes first
  int never_flew = fmaxf(peak_altitude_m, fabsf(sensors.altitude_m)) < BUMP_MAX_ALTITUDE_M;
  if (state != PAD_IDLE && never_flew && sensors.imu_ok) {
    if (rest_ms >= BUMP_REST_MS && sensors.baro_ok && sensors.pad_pressure_pa > 0.0f) {
      state = PAD_IDLE;
    } else if (state != POWERED_ASCENT && thrust_ms >= LAUNCH_TIME_MS) {
      launch(now);
    }
  }
}

static void steer(float dt_s)
{
  gimbal_deg[0] = 0.0f;
  gimbal_deg[1] = 0.0f;
  if (sensors.imu_ok) {
    estimate_tilt(sensors.gyro_dps, sensors.accel_g, dt_s, tilt_deg);
    if (state == POWERED_ASCENT) {
      gimbal_deg[0] = PID_Update(&pid_x, tilt_deg[0], sensors.gyro_dps[0], dt_s);
      gimbal_deg[1] = PID_Update(&pid_y, tilt_deg[1], sensors.gyro_dps[1], dt_s);
    }
  }
  Servo_Write(&servo_x, gimbal_deg[0] * SERVO_X_DEG_PER_GIMBAL_DEG);
  Servo_Write(&servo_y, gimbal_deg[1] * SERVO_Y_DEG_PER_GIMBAL_DEG);
}

static void handle_command(uint8_t id, uint8_t command)
{
  // The radio repeats a command until it hears back, so skip one we already did.
  // Disarm is always obeyed.
  if (id == 0 || (id == last_command_id && command != COMMAND_DISARM)) {
    return;
  }
  last_command_id = id;
  last_command_result = RESULT_ACCEPTED;
  if (command == COMMAND_DISARM) {
    armed = 0;
  } else if (command != COMMAND_ARM) {
    last_command_result = RESULT_UNKNOWN;
  } else if (state == PAD_IDLE) {
    armed = 1;
  } else {
    last_command_result = RESULT_REFUSED;
  }
}

static int is_logging(uint32_t now)
{
  return flash_ok && state != PAD_IDLE && now - launch_time_ms < LOG_MAX_MS;
}

static uint8_t status_flags(uint32_t now)
{
  uint8_t flags = 0;

  if (armed)               flags |= FLAG_ARMED;
  if (sensors.imu_ok)      flags |= FLAG_IMU_OK;
  if (sensors.baro_ok)     flags |= FLAG_BARO_OK;
  if (flash_ok)            flags |= FLAG_FLASH_OK;
  if (is_logging(now))     flags |= FLAG_LOGGING;
  if (TILT_IS_PLACEHOLDER) flags |= FLAG_TILT_PLACEHOLDER;
  if (fabsf(gimbal_deg[0]) >= GIMBAL_LIMIT_DEG || fabsf(gimbal_deg[1]) >= GIMBAL_LIMIT_DEG) {
    flags |= FLAG_GIMBAL_AT_LIMIT;
  }
  return flags;
}

static void write_log(uint32_t now)
{
  const LogRecord record = {
    .type = 1, .version = 2, .state = (uint8_t)state, .flags = status_flags(now), .time_ms = now,
    .accel_g = { sensors.accel_g[0], sensors.accel_g[1], sensors.accel_g[2] },
    .gyro_dps = { sensors.gyro_dps[0], sensors.gyro_dps[1], sensors.gyro_dps[2] },
    .pressure_pa = sensors.pressure_pa,
    .temperature_c = sensors.temperature_c,
    .altitude_m = sensors.altitude_m,
    .tilt_deg = { tilt_deg[0], tilt_deg[1] },
    .gimbal_deg = { gimbal_deg[0], gimbal_deg[1] }
  };

  if (W25Q_LogData(&flash, &record, sizeof(record)) == HAL_OK) {
    flash_fails = 0;
  } else if (++flash_fails >= FLASH_FAIL_LIMIT) {
    flash_ok = 0;             // full or broken: keep flying without it
  }
}

static void send_telemetry(uint32_t now)
{
  const Telemetry_t telemetry = {
    .time_ms = now, .state = (uint8_t)state, .flags = status_flags(now),
    .accel_g = { sensors.accel_g[0], sensors.accel_g[1], sensors.accel_g[2] },
    .gyro_dps = { sensors.gyro_dps[0], sensors.gyro_dps[1], sensors.gyro_dps[2] },
    .altitude_m = sensors.altitude_m,
    .pressure_pa = sensors.pressure_pa,
    .temperature_c = sensors.temperature_c,
    .tilt_deg = { tilt_deg[0], tilt_deg[1] },
    .gimbal_deg = { gimbal_deg[0], gimbal_deg[1] },
    .command_id = last_command_id, .command_result = last_command_result
  };

  Telemetry_Send(&telemetry);
}

// Slow blink = sensors and flash ok, fast blink = something failed
static void update_status_led(uint32_t now)
{
  uint32_t half_period_ms = (sensors.imu_ok && sensors.baro_ok && flash_ok) ? 500 : 100;

  HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin,
                    ((now / half_period_ms) & 1) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  Servo_Start(&servo_x);      // centred
  Servo_Start(&servo_y);
  Telemetry_Init(&huart2);
  flash_ok = W25Q_Init(&flash) == HAL_OK
          && flash.next_log_address + sizeof(LogRecord) < W25Q_TOTAL_SIZE;
  Sensors_Init(&sensors, &hi2c1);

  uint32_t last_loop_ms = HAL_GetTick();
  uint32_t loop_count = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    uint32_t dt_ms = now - last_loop_ms;
    if (dt_ms < LOOP_MS) {
      continue;
    }
    last_loop_ms = now;
    if (dt_ms > 50) {
      dt_ms = 50;             // one long pause must not jolt the PID
    }

    Sensors_Read(&sensors, state == PAD_IDLE && thrust_ms == 0);

    uint8_t command_id;
    uint8_t command;
    while (Telemetry_GetCommand(&command_id, &command)) {
      handle_command(command_id, command);
    }

    update_state(now, dt_ms);
    steer(dt_ms * 0.001f);

    if (is_logging(now)) {
      write_log(now);
    }
    if (++loop_count % TELEMETRY_EVERY == 0) {
      send_telemetry(now);
    }
    update_status_led(now);

    if (state != POWERED_ASCENT) {
      Sensors_RestartBroken(&sensors);
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */
  Sensors_FreeBus();

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 84-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 5000-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : STATUS_LED_Pin */
  GPIO_InitStruct.Pin = STATUS_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(STATUS_LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : FLASH_CS_Pin */
  GPIO_InitStruct.Pin = FLASH_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(FLASH_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : IMU_INT1_Pin IMU_INT2_Pin BARO_INT_Pin */
  GPIO_InitStruct.Pin = IMU_INT1_Pin|IMU_INT2_Pin|BARO_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
