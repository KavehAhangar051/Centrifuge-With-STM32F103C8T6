#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

extern TIM_HandleTypeDef htim2;

extern volatile uint32_t Motor_RPM;
extern volatile uint32_t Motor_Period_us;
extern volatile uint8_t Motor_Pulse_Seen;

void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
