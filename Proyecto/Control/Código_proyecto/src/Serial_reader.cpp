#include "Serial_reader.h"

namespace {
HardwareSerial* serialPort = nullptr;
int currentValue = 0;
bool taskStarted = false;
portMUX_TYPE valueMux = portMUX_INITIALIZER_UNLOCKED;

void serialReaderTask(void*) {
  bool hasDigit = false;
  bool invalid = false;
  int digit = 0;

  for (;;) {
    while (serialPort->available() > 0) {
      const char c = static_cast<char>(serialPort->read());

      if (c == '\n') {
        if (!invalid && hasDigit) {
          portENTER_CRITICAL(&valueMux);
          currentValue = digit;
          portEXIT_CRITICAL(&valueMux);
        }

        hasDigit = false;
        invalid = false;
        digit = 0;
      } else if (c == '\r') {
        // Admite el final de línea CRLF.
      } else if (c >= '0' && c <= '9' && !hasDigit) {
        digit = c - '0';
        hasDigit = true;
      } else {
        invalid = true;
      }
    }

    vTaskDelay(pdMS_TO_TICKS(2));
  }
}
}  // namespace

void serial_reader_begin(HardwareSerial& serial, uint32_t baud) {
  if (taskStarted) {
    return;
  }

  serialPort = &serial;
  serialPort->begin(baud);

  taskStarted = xTaskCreatePinnedToCore(
                    serialReaderTask,
                    "serial_reader",
                    2048,
                    nullptr,
                    1,
                    nullptr,
                    0) == pdPASS;
}

int serial_reader_get_value() {
  portENTER_CRITICAL(&valueMux);
  const int value = currentValue;
  portEXIT_CRITICAL(&valueMux);

  return value;
}