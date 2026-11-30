#pragma once

#include <Arduino.h>

void serial_reader_begin(HardwareSerial& serial = Serial, uint32_t baud = 115200);
int serial_reader_get_value();