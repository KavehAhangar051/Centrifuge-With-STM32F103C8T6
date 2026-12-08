/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Centrifuge RPM measurement using TIM2 input capture.
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"
#include "motor_control.h"

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
volatile uint32_t motor_rpm = 0U;
volatile uint32_t hall_pulse_count = 0U;
volatile uint16_t motor_target_rpm = 500U;
volatile uint8_t motor_control_fault = 0U;

#define HALL_PULSES_PER_REVOLUTION  1U
#define HALL_MIN_EDGE_INTERVAL_US   2000U
#define HALL_SIGNAL_TIMEOUT_MS      3000U
#define TIM2_COUNTER_HZ             1000000U
#define TIM2_COUNTER_PERIOD         65536UL

static volatile uint32_t tim2_overflow_count = 0U;
static uint32_t previous_capture_us = 0U;
static volatile uint8_t first_capture_received = 0U;
static volatile uint32_t last_valid_pulse_ms = 0U;
static volatile uint8_t motor_feedback_seen = 0U;
static MotorControl_t motor_controller;
static float filtered_motor_rpm = 0.0f;
static uint32_t motor_start_tick = 0U;
static uint32_t last_control_tick = 0U;
static uint16_t motor_pwm_permille = 0U;

#define MOTOR_CONTROL_PERIOD_MS       50U
#define MOTOR_FEEDBACK_TIMEOUT_MS     1500U
#define MOTOR_STARTUP_TIMEOUT_MS      5000U
#define MOTOR_MAX_TARGET_RPM          3000U
#define MOTOR_PWM_TIMER_PERIOD        399U
/* USER CODE END PV */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);

/* USER CODE BEGIN 0 */
static uint32_t TIM2_GetCaptureTimestamp(uint32_t capture_value)
{
  uint32_t overflow_snapshot = tim2_overflow_count;

  /* TIM2 is 16-bit on STM32F103. HAL services CC1 before the update flag. */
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

  if (first_capture_received != 0U)
  {
    pulse_period_us = current_capture_us - previous_capture_us;

    /* Reject switch bounce and short electrical glitches. */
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
  motor_feedback_seen = 1U;
  hall_pulse_count++;
}
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();

  MotorControl_Init(&motor_controller);
  motor_start_tick = HAL_GetTick();
  last_control_tick = motor_start_tick;

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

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
    uint32_t now = HAL_GetTick();

    if ((first_capture_received != 0U) &&
        ((now - last_valid_pulse_ms) >= HALL_SIGNAL_TIMEOUT_MS))
    {
      motor_rpm = 0U;
      first_capture_received = 0U;
    }

    if (motor_target_rpm == 0U)
    {
      motor_control_fault = 0U;
      motor_feedback_seen = 0U;
      motor_start_tick = now;
    }
    else
    {
      if ((motor_feedback_seen != 0U) &&
          ((now - last_valid_pulse_ms) > MOTOR_FEEDBACK_TIMEOUT_MS))
      {
        motor_control_fault = 1U;
      }
      else if ((motor_feedback_seen == 0U) &&
               ((now - motor_start_tick) > MOTOR_STARTUP_TIMEOUT_MS))
      {
        motor_control_fault = 1U;
      }
    }

    if ((now - last_control_tick) >= MOTOR_CONTROL_PERIOD_MS)
    {
      uint32_t elapsed_ms = now - last_control_tick;
      float elapsed_seconds = (float)elapsed_ms / 1000.0f;
      uint16_t safe_target = motor_target_rpm;

      last_control_tick = now;
      if (safe_target > MOTOR_MAX_TARGET_RPM)
      {
        safe_target = MOTOR_MAX_TARGET_RPM;
      }

      /* Latch a stop if measured speed exceeds target by 20% + 50 RPM. */
      if ((safe_target > 0U) &&
          (motor_rpm > ((uint32_t)safe_target + (safe_target / 5U) + 50U)))
      {
        motor_control_fault = 1U;
      }

      /* First-order low-pass filter suppresses capture jitter. */
      filtered_motor_rpm += 0.25f * ((float)motor_rpm - filtered_motor_rpm);

      if (motor_control_fault != 0U)
      {
        MotorControl_Reset(&motor_controller);
        motor_pwm_permille = 0U;
      }
      else
      {
        motor_pwm_permille = MotorControl_Update(&motor_controller,
                                                  safe_target,
                                                  filtered_motor_rpm,
                                                  elapsed_seconds);
      }

      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1,
          ((uint32_t)motor_pwm_permille * MOTOR_PWM_TIMER_PERIOD) / 1000U);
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
  htim2.Init.Prescaler = 7U; /* 8 MHz / 8 = 1 MHz (1 us per timer tick). */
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

static void MX_TIM3_Init(void)
{
  TIM_OC_InitTypeDef pwm_config = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0U;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = MOTOR_PWM_TIMER_PERIOD;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  pwm_config.OCMode = TIM_OCMODE_PWM1;
  pwm_config.Pulse = 0U;
  pwm_config.OCPolarity = TIM_OCPOLARITY_HIGH;
  pwm_config.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &pwm_config, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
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
