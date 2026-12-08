#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>

typedef struct
{
  float integral;
  float output_permille;
} MotorControl_t;

void MotorControl_Init(MotorControl_t *controller);
uint16_t MotorControl_Update(MotorControl_t *controller,
                             uint16_t target_rpm,
                             float measured_rpm,
                             float elapsed_seconds);
void MotorControl_Reset(MotorControl_t *controller);

#endif
