#include "headers.h"

void setup()
{
  Serial.begin(115200);
  motor_begin();
  Sensors_Setup();
}

void loop()
{
  PID pidController;
  pidController.Run();
}