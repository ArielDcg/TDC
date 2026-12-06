#include "Motor.h"
void motor_begin()
{
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  analogWriteFrequency(IN1, PWM_FREQUENCY);
  analogWriteFrequency(IN2, PWM_FREQUENCY);
#else
  analogWriteFrequency(PWM_FREQUENCY);
#endif
  stopMotor();
}

int percentToPWM(double percent)
{
  const double clamped = constrain(percent, 0.0, 100.0);
  return constrain(static_cast<int>(lround(clamped * 2.55)), 0, 255);
}

void setMotorPWM(int pwmValue)
{
  analogWrite(IN1, pwmValue);
  analogWrite(IN2, 0);
}

void stopMotor()
{
  analogWrite(IN1, 0);
  analogWrite(IN2, 0);
}
