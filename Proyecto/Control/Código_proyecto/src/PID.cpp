#include "PID.h"
#include "Motor.h"
#include "Sensores.h"
#include "Serial_reader.h"

namespace {
double Integral = 0;
double Derivada = 0;
double Proporcional = 0;
double Ts = 5;
double angle = 0;
double error = 0;
double lastError = 0;
double u = 0;
double lastu = 0;
unsigned long last_Samble_time = 0;
double reference = 60 * ANG_TO_DEG;
double N = 1e9;
double last_Derivada = 0;
bool firstRun = true;

// double Ki = 766.4;
// double Kp = 965.664;
// double Kd = 331.232;

// double Ki = 126.0;
// double Kp = 260.82;
// double Kd = 118.19;

// double Ki = 188.016;
// double Kp = 94.008;
// double Kd = 11.751;

double Kp = 85.4038;
double Ki = 179.7975;
double Kd = 7.853;

// MUY LENTO
// double Kp = 12.5952;
// double Ki = 30.72;
// double Kd = 1.2718;

double derivativo(double error, double lastError, double TsSec, double N,
                  double Kd, double &last_Derivada) {
  Derivada = (Kd * N / (1.0 + N * TsSec)) * (error - lastError) +
             (1.0 / (1.0 + N * TsSec)) * last_Derivada;
  last_Derivada = Derivada;
  return Derivada;
}
} // namespace

void PID::Reset() {
  Integral = 0.0;
  Derivada = 0.0;
  last_Derivada = 0.0;
  lastError = 0.0;
  u = 0.0;
  lastu = 0.0;
  firstRun = true;
  last_Samble_time = millis();
}

void PID::Run() {
  const unsigned long now = millis();
  if (now - last_Samble_time >= static_cast<unsigned long>(Ts)) {
    last_Samble_time = now;

    angle = readAngle();
    reference = trajectory_update(Ts / 1000.0, angle / ANG_TO_DEG);
    error = reference - angle;
    if (firstRun) {
      lastError = error;
      firstRun = false;
    }

    Derivada = derivativo(error, lastError, Ts / 1000.0, N, Kd, last_Derivada);

    Proporcional = Kp * error;

    const SystemCommandState st = serial_reader_get_state();

    // Anti-windup por clamping condicional (conmutable desde el menu)
    const double nextIntegral = Integral + Ki * error * (Ts / 1000.0);
    const double u_try = Proporcional + nextIntegral + Derivada;
    if (!st.antiWindupEnabled ||
        !((u_try > 100.0 && error > 0.0) || (u_try < 0.0 && error < 0.0))) {
      Integral = nextIntegral;
    }

    u = Proporcional + Integral + Derivada;
    lastu = u;

    if (u > 100.0) {
      u = 100.0;
    }

    if (u < 0.0) {
      u = 0.0;
    }

    setMotorPWM(percentToPWM(u));
    lastError = error;

    if (st.teleplotEnabled) {
      sendTeleplotTelemetry(reference, angle, error, u, lastu);
    }
  }
}
