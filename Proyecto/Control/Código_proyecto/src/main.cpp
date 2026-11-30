#include "headers.h"
#include "Serial_reader.h"

void setup()
{
  serial_reader_begin(Serial, 115200);
  motor_begin();
  Sensors_Setup();
}

void loop()
{
  const int valorSerial = serial_reader_get_value();
  int lastSerial = 0;

  if (valorSerial != lastSerial) {
    Serial.print("Valor recibido: ");
    Serial.println(valorSerial);
    lastSerial = valorSerial;
    stopMotor(); 
    delay(1000);
  }
  
  if (valorSerial == 1) {
    PID pidController;
    pidController.Run();
  } else if (valorSerial == 2) {
    PI_D pi_dController;
    pi_dController.Run();
  } else if (valorSerial == 3) {
    Hinf hinfController;
    hinfController.Run();
  }else if (valorSerial == 4) {
    MRAC mracController;
    mracController.Run();
  }else {
    
  }
  
  
  
  
}