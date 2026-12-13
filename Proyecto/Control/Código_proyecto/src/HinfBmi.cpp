#include "HinfBmi.h"
#include "HinfBmi_coefs.h"
#include "Motor.h"
#include "Sensores.h"
#include "Serial_reader.h"

#include <Arduino.h>
#include <math.h>

namespace {
constexpr double RAD2DEG = 180.0 / 3.14159265358979323846;
constexpr double U_MIN = 0.0;
constexpr double U_MAX = 100.0;
constexpr int TELEM_DIV =
    (HINF_TS_US >= 30000UL) ? 1 : static_cast<int>(30000UL / HINF_TS_US);

static_assert(HINF_N >= 1, "HINF_N debe ser >= 1");
static_assert(HINF_NU == 2, "HinfBmi requiere HINF_NU == 2");

double x[HINF_N] = {};
double rPrevRad = 0.0;
double omega = 0.0;
uint32_t lastTick = 0;
int telemCount = 0;
bool initialized = false;
}  // namespace

void HinfBmi::Reset() {
  for (int i = 0; i < HINF_N; ++i) {
    x[i] = 0.0;
  }
  rPrevRad = 0.0;
  omega = 0.0;
  lastTick = 0;
  telemCount = 0;
  initialized = false;
  stopMotor();
}

void HinfBmi::Run(bool motorHabilitado) {
  if (!initialized) {
    rPrevRad = static_cast<double>(readAngle());
    omega = 0.0;
    double omegaInit = 0.0;
    if (readGyroRadPerSec(omegaInit) && isfinite(omegaInit)) {
      omega = omegaInit;
    }
    lastTick = micros();
    telemCount = 0;
    initialized = true;
    Serial.printf("%s | orden=%d | entradas=%d | Ts=%.1f ms\r\n",
                  motorHabilitado ? "H-inf+BMI ACTIVO" : "H-inf+BMI EN SECO",
                  HINF_N, HINF_NU, HINF_TS_S * 1000.0);
    return;
  }

  const uint32_t nowUs = micros();
  if (static_cast<uint32_t>(nowUs - lastTick) < HINF_TS_US) {
    return;
  }
  lastTick = (static_cast<uint32_t>(nowUs - lastTick) > 2UL * HINF_TS_US)
                 ? nowUs
                 : (lastTick + HINF_TS_US);

  // 1. Lectura de sensores (AS5600 + BMI160) y referencia
  const double theta = static_cast<double>(readAngle());
  double omegaSample = 0.0;
  if (readGyroRadPerSec(omegaSample) && isfinite(omegaSample)) {
    omega = omegaSample;
  }

  const SystemCommandState st = serial_reader_get_state();
  const double rTheta = trajectory_update(HINF_TS_S, theta * RAD2DEG);
  const double rOmega =
      (st.trajMode == TRAJ_RAMP) ? ((rTheta - rPrevRad) / HINF_TS_S) : 0.0;
  rPrevRad = rTheta;

  // 2. Salida de control: u[k] = C_d * x[k] + D_d * e[k]
  const double e[2] = {rTheta - theta, rOmega - omega};
  double u_uns = 0.0;
  for (int j = 0; j < HINF_NU; ++j) {
    u_uns += HINF_DD[j] * e[j];
  }
  for (int i = 0; i < HINF_N; ++i) {
    u_uns += HINF_CD[i] * x[i];
  }

  if (!isfinite(u_uns)) {
    Reset();
    return;
  }

  const double u = constrain(u_uns, U_MIN, U_MAX);
  const bool sat = (u_uns > U_MAX) || (u_uns < U_MIN);

  // 3. Actuacion inmediata
  if (motorHabilitado) {
    setMotorPWM(constrain(static_cast<int>(lround(u * 2.55)), 0, 255));
  } else {
    stopMotor();
  }

  // 4. Actualizacion de estados: x[k+1] = A_d * x[k] + B_d * e[k]
  double xn[HINF_N];
  for (int i = 0; i < HINF_N; ++i) {
    double acc = 0.0;
    for (int j = 0; j < HINF_N; ++j) {
      acc += HINF_AD[i][j] * x[j];
    }
    for (int j = 0; j < HINF_NU; ++j) {
      acc += HINF_BD[i][j] * e[j];
    }
    xn[i] = acc;
  }

  // Modos rapidos siempre evolucionan; anti-windup condicional solo sobre x[0]
  for (int i = 1; i < HINF_N; ++i) {
    x[i] = xn[i];
  }
  const bool congelarInt =
      sat && st.antiWindupEnabled &&
      ((u_uns > U_MAX && HINF_CD[0] * xn[0] > HINF_CD[0] * x[0]) ||
       (u_uns < U_MIN && HINF_CD[0] * xn[0] < HINF_CD[0] * x[0]));
  if (!congelarInt) {
    x[0] = xn[0];
  }

  // 5. Telemetria Teleplot cada ~30 ms
  if (++telemCount >= TELEM_DIV) {
    telemCount = 0;
    if (st.teleplotEnabled) {
      Serial.printf(">Referencia[°]:%.2f\r\n", rTheta * RAD2DEG);
      Serial.printf(">Angulo[°]:%.2f\r\n", theta * RAD2DEG);
      Serial.printf(">Error[°]:%.2f\r\n", e[0] * RAD2DEG);
      Serial.printf(">V_ang[deg/s]:%.2f\r\n", omega * RAD2DEG);
      Serial.printf(">Control[PWM]:%.2f\r\n", u);
      Serial.printf(">Control_no_sat[PWM]:%.2f\r\n", u_uns);
    }
  }
}
