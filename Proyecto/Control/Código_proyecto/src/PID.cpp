#include "PID.h"
#include "Motor.h"
#include "Sensores.h"
#include "Serial_reader.h"

namespace {
struct PIDGains {
  double Kp;
  double Ki;
  double Kd;
  double N;
};

// [1] PID FINAL (ajuste fino 1a: Suave/Equilibrado, estable 10..165 deg, 1LSB=1.91%)
constexpr PIDGains GAINS_FINAL = {98.0, 150.0, 14.5, 150.0};

// Anterior [1] (baseline de 278fad1 + N=150), comentado como referencia:
// constexpr PIDGains GAINS_ORIGINAL = {94.008, 188.016, 11.751, 150.0};

double Integral = 0;
double Derivada = 0;
double Proporcional = 0;
constexpr uint32_t PID_TS_US = 5000UL;  // 200 Hz (Ts = 5 ms)
constexpr double PID_TS_S = 0.005;
double angle = 0;
double error = 0;
double lastError = 0;
double u = 0;
double lastu = 0;
uint32_t lastSampleUs = 0;
double reference = 60 * ANG_TO_DEG;
double N = 150.0;
double last_Derivada = 0;
bool firstRun = true;

// double Ki = 766.4;
// double Kp = 965.664;
// double Kd = 331.232;

// double Ki = 126.0;
// double Kp = 260.82;
// double Kd = 118.19;

// Ganancias finales (PID 1a) + filtro N=150 (anterior [1]: 94.008/188.016/11.751)
double Kp = 98.0;
double Ki = 150.0;
double Kd = 14.5;

// Ganancias anteriores (menor Kd -> menor margen de fase y oscilacion a ~1.9 Hz)
// double Kp = 85.4038;
// double Ki = 179.7975;
// double Kd = 7.853;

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
  lastSampleUs = micros();
}

void PID::Run(PIDPreset /*preset*/) {
  const uint32_t nowUs = micros();
  if (static_cast<uint32_t>(nowUs - lastSampleUs) < PID_TS_US) {
    return;
  }
  if (static_cast<uint32_t>(nowUs - lastSampleUs) > 2UL * PID_TS_US) {
    lastSampleUs = nowUs;
  } else {
    lastSampleUs += PID_TS_US;
  }

  const PIDGains& gains = GAINS_FINAL;

  angle = readAngle();
  reference = trajectory_update(PID_TS_S, angle / ANG_TO_DEG);
  error = reference - angle;
  if (firstRun) {
    lastError = error;
    firstRun = false;
  }

  const SystemCommandState st = serial_reader_get_state();
  Derivada = derivativo(error, lastError, PID_TS_S, gains.N, gains.Kd, last_Derivada);

  Proporcional = gains.Kp * error;

  // Anti-windup por clamping condicional (conmutable desde el menu)
  const double nextIntegral = Integral + gains.Ki * error * PID_TS_S;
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
