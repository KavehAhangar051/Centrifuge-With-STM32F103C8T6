/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Centrifuge RPM measurement test using a push button.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"

TIM_HandleTypeDef htim2;

/* RPM measurement configuration */
#define TIMER_TICK_HZ              1000000ULL
#define PULSES_PER_REVOLUTION      1ULL
#define MIN_PULSE_INTERVAL_US      12000ULL
#define NO_PULSE_TIMEOUT_MS        1000U

volatile uint32_t Motor_RPM = 0U;
volatile uint32_t Motor_Period_us = 0U;
volatile uint8_t  Motor_Pulse_Seen = 0U;

static volatile uint32_t tim2_overflow_count = 0U;
static uint64_t last_pulse_timestamp_us = 0ULL;
static uint32_t last_pulse_tick_ms = 0U;
static uint8_t have_previous_pulse = 0U;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_TIM2_Init();

  /* Start TIM2 input capture on PA0 (TIM2_CH1). */
  if (HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  /* Also interrupt on each TIM2 counter overflow to extend its 16-bit range. */
  __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);

  while (1)
  {
    /* A stopped motor (or no more button presses) must report zero RPM. */
    if ((Motor_Pulse_Seen != 0U) &&
        ((HAL_GetTick() - last_pulse_tick_ms) > NO_PULSE_TIMEOUT_MS))
    {
      Motor_RPM = 0U;
      Motor_Pulse_Seen = 0U;
      have_previous_pulse = 0U;
    }

    /*
     * Debug these variables in Keil Live Watch:
     *   Motor_RPM          - calculated RPM
     *   Motor_Period_us    - time between accepted button presses
     *   Motor_Pulse_Seen   - becomes 1 after the first accepted press
     */
  }
}

static void MX_TIM2_Init(void)
{
  TIM_IC_InitTypeDef sConfigIC = {0};

  /*
   * Current project clock remains HSI = 8 MHz.
   * TIM2 clock = 8 MHz, PSC = 7 -> counter tick = 1 us.
   * TIM2 is 16-bit, so the update interrupt extends its time range.
   */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 7U;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 0xFFFFU;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }

  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0U;

  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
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
  uint32_t captured_count;
  uint32_t overflow_snapshot;
  uint64_t capture_timestamp_us;
  uint64_t pulse_period_us;

  if ((htim->Instance != TIM2) || (htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1))
  {
    return;
  }

  captured_count = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
  overflow_snapshot = tim2_overflow_count;

  /*
   * Resolve the race where capture and timer overflow happen together.
   * If UIF is pending and CCR1 is in the lower half, the capture happened
   * just after wrap but before the update ISR incremented the high word.
   */
  if ((__HAL_TIM_GET_FLAG(htim, TIM_FLAG_UPDATE) != RESET) &&
      (captured_count < 0x8000U))
  {
    overflow_snapshot++;
  }

  capture_timestamp_us = (((uint64_t)overflow_snapshot) << 16) |
                         (uint64_t)captured_count;

  /* Ignore contact bounce; one accepted falling edge represents one turn. */
  if (have_previous_pulse == 0U)
  {
    last_pulse_timestamp_us = capture_timestamp_us;
    last_pulse_tick_ms = HAL_GetTick();
    have_previous_pulse = 1U;
    Motor_Pulse_Seen = 1U;
    return;
  }

  if (capture_timestamp_us <= last_pulse_timestamp_us)
  {
    return;
  }

  pulse_period_us = capture_timestamp_us - last_pulse_timestamp_us;

  if (pulse_period_us < MIN_PULSE_INTERVAL_US)
  {
    return;
  }

  last_pulse_timestamp_us = capture_timestamp_us;
  last_pulse_tick_ms = HAL_GetTick();
  Motor_Pulse_Seen = 1U;

  if (pulse_period_us <= 60000000ULL)
  {
    Motor_Period_us = (uint32_t)pulse_period_us;
    Motor_RPM = (uint32_t)((60000000ULL * PULSES_PER_REVOLUTION) /
                           pulse_period_us);
  }
  else
  {
    Motor_Period_us = (uint32_t)pulse_period_us;
    Motor_RPM = 0U;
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

static void MX_GPIO_Init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*
   * Test button wiring:
   *   PA0 ---- push button ---- GND
   * Internal pull-up keeps PA0 HIGH while released.
   * Pressing the button creates a falling edge for TIM2_CH1.
   */
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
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
