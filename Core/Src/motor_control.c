#include "motor_control.h"

#define MOTOR_PWM_MAX_PERMILLE       650.0f
#define MOTOR_PWM_SLEW_PER_UPDATE     10.0f
#define MOTOR_PI_KP                  0.65f
#define MOTOR_PI_KI                  0.18f
#define MOTOR_SPEED_DEADBAND_RPM     3.0f
#define MOTOR_INTEGRAL_MIN           0.0f
#define MOTOR_INTEGRAL_MAX           500.0f

static float Clamp(float value, float minimum, float maximum)
{
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}

void MotorControl_Init(MotorControl_t *controller)
{
  if (controller == 0) return;
  controller->integral = 0.0f;
  controller->output_permille = 0.0f;
}

void MotorControl_Reset(MotorControl_t *controller)
{
  MotorControl_Init(controller);
}

uint16_t MotorControl_Update(MotorControl_t *controller,
                             uint16_t target_rpm,
                             float measured_rpm,
                             float elapsed_seconds)
{
  float error;
  float proposed_integral;
  float requested_output;
  float limited_output;

  if (controller == 0) return 0U;

  if ((target_rpm == 0U) || (elapsed_seconds <= 0.0f) ||
      (elapsed_seconds > 0.25f))
  {
    if (target_rpm == 0U) MotorControl_Reset(controller);
    return (uint16_t)(controller->output_permille + 0.5f);
  }

  error = (float)target_rpm - measured_rpm;
  if ((error < MOTOR_SPEED_DEADBAND_RPM) &&
      (error > -MOTOR_SPEED_DEADBAND_RPM))
  {
    error = 0.0f;
  }

  proposed_integral = Clamp(controller->integral +
                            (MOTOR_PI_KI * error * elapsed_seconds),
                            MOTOR_INTEGRAL_MIN, MOTOR_INTEGRAL_MAX);
  requested_output = (MOTOR_PI_KP * error) + proposed_integral;

  /* Conditional integration prevents windup at either output limit. */
  if (!(((requested_output > MOTOR_PWM_MAX_PERMILLE) && (error > 0.0f)) ||
        ((requested_output < 0.0f) && (error < 0.0f))))
  {
    controller->integral = proposed_integral;
  }

  requested_output = (MOTOR_PI_KP * error) + controller->integral;
  requested_output = Clamp(requested_output, 0.0f, MOTOR_PWM_MAX_PERMILLE);

  /* Limit duty-cycle movement to avoid abrupt torque and speed changes. */
  limited_output = Clamp(requested_output,
                         controller->output_permille - MOTOR_PWM_SLEW_PER_UPDATE,
                         controller->output_permille + MOTOR_PWM_SLEW_PER_UPDATE);
  controller->output_permille = Clamp(limited_output, 0.0f,
                                      MOTOR_PWM_MAX_PERMILLE);

  return (uint16_t)(controller->output_permille + 0.5f);
}
