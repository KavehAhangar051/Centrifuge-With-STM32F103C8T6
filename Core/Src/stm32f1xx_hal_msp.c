#include "main.h"

void HAL_MspInit(void)
{
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_RCC_PWR_CLK_ENABLE();

  /* Keep SWD enabled for ST-Link debugging; disable JTAG only. */
  __HAL_AFIO_REMAP_SWJ_NOJTAG();
}

void HAL_TIM_IC_MspInit(TIM_HandleTypeDef *htim_ic)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if (htim_ic->Instance == TIM2)
  {
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* PA0 is the default TIM2_CH1 input-capture pin. */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(TIM2_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
  }
}
