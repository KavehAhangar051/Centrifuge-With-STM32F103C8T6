/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Centrifuge RPM measurement using TIM2 input capture.
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
/* Live RPM value: add motor_rpm to the Keil Watch window. */
volatile uint32_t motor_rpm = 0U;

/* Diagnostic counters, also visible in Keil Watch. */
volatile uint32_t hall_pulse_count = 0U;
volatile uint32_t hall_capture_overrun_count = 0U;

#define HALL_PULSES_PER_REVOLUTION  1U
#define HALL_MIN_EDGE_INTERVAL_US   2000U
#define HALL_SIGNAL_TIMEOUT_MS      3000U
#define TIM2_COUNTER_HZ             1000000U
#define TIM2_COUNTER_PERIOD         65536UL

static volatile uint32_t tim2_overflow_count = 0U;
static uint32_t previous_capture_us = 0U;
static uint8_t first_capture_received = 0U;
static uint32_t last_valid_pulse_ms = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);

/* USER CODE BEGIN 0 */
static uint32_t TIM2_GetCaptureTimestamp(uint32_t capture_value)
{
  uint32_t overflow_snapshot = tim2_overflow_count;

  /*
   * TIM2 is 16-bit on STM32F103. If an overflow is pending and the captured
   * count is in the lower half, the edge occurred after that overflow.
   * HAL handles CC1 before UIF in TIM2_IRQHandler, so account for it here.
   */
  if ((__HAL_TIM_GET_FLAG(&htim2, TIM_FLAG_UPDATE) != RESET) &&
      (capture_value < 0x8000U))
  {
    overflow_snapshot++;
  }

  return ((overflow_snapshot * TIM2_COUNTER_PERIOD) + capture_value);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM2)
  {
    tim2_overflow_count++;
  }
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  uint32_t capture_value;
  uint32_t current_capture_us;
  uint32_t pulse_period_us;

  if ((htim->Instance != TIM2) || (htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1))
  {
    return;
  }

  capture_value = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
  current_capture_us = TIM2_GetCaptureTimestamp(capture_value);

  /* Reject switch bounce / very short electrical glitches. */
  if (first_capture_received != 0U)
  {
    pulse_period_us = current_capture_us - previous_capture_us;

    if (pulse_period_us < HALL_MIN_EDGE_INTERVAL_US)
    {
      return;
    }

    motor_rpm = (60UL * TIM2_COUNTER_HZ) /
                (pulse_period_us * HALL_PULSES_PER_REVOLUTION);
  }
  else
  {
    first_capture_received = 1U;
  }

  previous_capture_us = current_capture_us;
  last_valid_pulse_ms = HAL_GetTick();
  hall_pulse_count++;
}
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_TIM2_Init();

  /* Start the free-running 1 MHz timebase and falling-edge capture on PA0. */
  if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  while (1)
  {
    /* Stop displaying stale RPM after the sensor stops producing pulses. */
    if ((first_capture_received != 0U) &&
        ((HAL_GetTick() - last_valid_pulse_ms) >= HALL_SIGNAL_TIMEOUT_MS))
    {
      motor_rpm = 0U;
      first_capture_received = 0U;
    }
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_TIM2_Init(void)
{
  TIM_ClockConfigTypeDef clock_source = {0};
  TIM_IC_InitTypeDef input_capture = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 7U; /* 8 MHz / (7 + 1) = 1 MHz, i.e. 1 us/tick */
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 0xFFFFU;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }

  clock_source.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &clock_source) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }

  input_capture.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  input_capture.ICSelection = TIM_ICSELECTION_DIRECTTI;
  input_capture.ICPrescaler = TIM_ICPSC_DIV1;
  input_capture.ICFilter = 4U;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &input_capture, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* PA0 is TIM2_CH1 input; use pull-up for open-collector Hall sensors
     and for a push button wired between PA0 and GND. */
  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = GPIO_PIN_0;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &gpio);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif
