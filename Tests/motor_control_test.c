#include <assert.h>
#include <stdint.h>
#include "motor_control.h"

int main(void)
{
  MotorControl_t c;
  uint16_t duty;
  unsigned i;

  MotorControl_Init(&c);
  assert(MotorControl_Update(&c, 0U, 0.0f, 0.05f) == 0U);

  /* A positive speed error must increase PWM, without exceeding its limit. */
  duty = MotorControl_Update(&c, 500U, 0.0f, 0.05f);
  assert(duty > 0U && duty <= 10U);
  for (i = 0U; i < 200U; ++i)
    duty = MotorControl_Update(&c, 500U, 0.0f, 0.05f);
  assert(duty <= 650U);

  /* Overspeed must reduce the requested duty gradually. */
  {
    uint16_t previous = duty;
    duty = MotorControl_Update(&c, 500U, 900.0f, 0.05f);
    assert(duty <= previous);
  }

  /* A zero target is an immediate stop/reset command. */
  assert(MotorControl_Update(&c, 0U, 500.0f, 0.05f) == 0U);
  assert(c.integral == 0.0f && c.output_permille == 0.0f);

  /* Invalid/late control intervals must not advance the controller. */
  duty = MotorControl_Update(&c, 500U, 0.0f, 1.0f);
  assert(duty == 0U);
  return 0;
}
