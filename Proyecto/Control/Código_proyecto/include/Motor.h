#pragma once

#include <Arduino.h>

#define IN1 25
#define IN2 26
#define PWM_FREQUENCY 20000

void motor_begin();
int percentToPWM(double percent);
void setMotorPWM(int pwmValue);
void stopMotor();
