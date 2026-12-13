#include "HinfInv.h"
#include "HinfInv_coefs.h"
#include "Motor.h"
#include "Sensores.h"
#include "Serial_reader.h"

#include <Arduino.h>
#include <math.h>

namespace {
constexpr double RAD2DEG = 180.0 / 3.14159265358979323846;
constexpr double U_MIN = 0.0;
constexpr double U_MAX = 100.0;
constexpr int MAX_GYRO_FAILS = 5;
constexpr int TELEM_DIV =
    (HINF_INV_TS_US >= 30000UL) ? 1 : static_cast<int>(30000UL / HINF_INV_TS_US);

static_assert(HINF_INV_N >= 1, "HINF_INV_N debe ser >= 1");
static_assert(HINF_INV_N_SLOW >= 0 && HINF_INV_N_SLOW <= HINF_INV_N,
              "HINF_INV_N_SLOW debe estar en [0, HINF_INV_N]");
static_assert(HINF_INV_NU == 1 || HINF_INV_NU == 2, "HINF_INV_NU debe ser 1 o 2");

double x[HINF_INV_N] = {};
double rPrevRad = 0.0;
double omega = 0.0;
uint32_t lastTick = 0;
int telemCount = 0;
int gyroFailCount = 0;
bool initialized = false;
}  // namespace

void HinfInv::Reset() {
  for (int i = 0; i < HINF_INV_N; ++i) {
    x[i] = 0.0;
  }
  rPrevRad = 0.0;
  omega = 0.0;
  lastTick = 0;
  telemCount = 0;
  gyroFailCount = 0;
  initialized = false;
  stopMotor();
}

void HinfInv::Run(bool motorHabilitado) {
  if (!initialized) {
    rPrevRad = static_cast<double>(readAngle());
    omega = 0.0;
    double omegaInit = 0.0;
    if (readGyroRadPerSec(omegaInit) && isfinite(omegaInit)) {
      omega = omegaInit;
    }
    lastTick = micros();
    telemCount = 0;
    gyroFailCount = 0;
    initialized = true;
    Serial.printf(
        "%s | orden=%d | lentos=%d | entradas=%d | kg=%.2f %%PWM | Ts=%.1f ms\r\n",
        motorHabilitado ? "H-inf Din. Inv. ACTIVO" : "H-inf Din. Inv. EN SECO",
        HINF_INV_N, HINF_INV_N_SLOW, HINF_INV_NU, HINF_INV_KG_PWM, HINF_INV_TS_S * 1000.0);
    return;
  }

  const uint32_t nowUs = micros();
  if (static_cast<uint32_t>(nowUs - lastTick) < HINF_INV_TS_US) {
    return;
  }
  lastTick = (static_cast<uint32_t>(nowUs - lastTick) > 2UL * HINF_INV_TS_US)
                 ? nowUs
                 : (lastTick + HINF_INV_TS_US);

  // 1. Lectura de sensores y referencia
  const double theta = static_cast<double>(readAngle());
  if (!isfinite(theta)) {
    stopMotor();
    return;
  }

  if (HINF_INV_NU >= 2) {
    double omegaSample = 0.0;
    if (readGyroRadPerSec(omegaSample) && isfinite(omegaSample)) {
      omega = omegaSample;
      gyroFailCount = 0;
    } else if (++gyroFailCount >= MAX_GYRO_FAILS) {
      Reset();
      return;
    }
  }

  const SystemCommandState st = serial_reader_get_state();
  const double rTheta = trajectory_update(HINF_INV_TS_S, theta * RAD2DEG);
  const double rOmega =
      (st.trajMode == TRAJ_RAMP) ? ((rTheta - rPrevRad) / HINF_INV_TS_S) : 0.0;
  rPrevRad = rTheta;

  // 2. Ley de control: u = kg*sin(theta) + C_d*x + D_d*e
  const double e[2] = {rTheta - theta, rOmega - omega};
  const double u_grav = HINF_INV_KG_PWM * sin(theta);
  double u_hinf = 0.0;
  for (int j = 0; j < HINF_INV_NU; ++j) {
    u_hinf += HINF_INV_DD[j] * e[j];
  }
  for (int i = 0; i < HINF_INV_N; ++i) {
    u_hinf += HINF_INV_CD[i] * x[i];
  }
  const double u_uns = u_grav + u_hinf;

  if (!isfinite(u_uns)) {
    Reset();
    return;
  }

  const double u = constrain(u_uns, U_MIN, U_MAX);
  const bool sat = (u_uns > U_MAX) || (u_uns < U_MIN);

  // 3. Actuacion inmediata
  if (motorHabilitado) {
    setMotorPWM(percentToPWM(u));
  } else {
    stopMotor();
  }

  // 4. Actualizacion de estados: x[k+1] = A_d*x[k] + B_d*e[k]
  double xn[HINF_INV_N];
  for (int i = 0; i < HINF_INV_N; ++i) {
    double acc = 0.0;
    for (int j = 0; j < HINF_INV_N; ++j) {
      acc += HINF_INV_AD[i][j] * x[j];
    }
    for (int j = 0; j < HINF_INV_NU; ++j) {
      acc += HINF_INV_BD[i][j] * e[j];
    }
    xn[i] = acc;
  }

  // Modos rapidos siempre evolucionan; anti-windup condicional sobre modos lentos (0..HINF_INV_N_SLOW-1)
  for (int i = HINF_INV_N_SLOW; i < HINF_INV_N; ++i) {
    x[i] = xn[i];
  }
  for (int i = 0; i < HINF_INV_N_SLOW; ++i) {
    const bool congelarModo =
        sat && st.antiWindupEnabled &&
        ((u_uns > U_MAX && HINF_INV_CD[i] * xn[i] > HINF_INV_CD[i] * x[i]) ||
         (u_uns < U_MIN && HINF_INV_CD[i] * xn[i] < HINF_INV_CD[i] * x[i]));
    if (!congelarModo) {
      x[i] = xn[i];
    }
  }

  // 5. Telemetria Teleplot cada ~30 ms
  if (++telemCount >= TELEM_DIV) {
    telemCount = 0;
    if (st.teleplotEnabled) {
      if (HINF_INV_NU == 1) {
        double omegaTelem = 0.0;
        if (readGyroRadPerSec(omegaTelem) && isfinite(omegaTelem)) {
          omega = omegaTelem;
        }
      }
      Serial.printf(">Referencia[°]:%.2f\r\n", rTheta * RAD2DEG);
      Serial.printf(">Angulo[°]:%.2f\r\n", theta * RAD2DEG);
      Serial.printf(">Error[°]:%.2f\r\n", e[0] * RAD2DEG);
      Serial.printf(">V_ang[deg/s]:%.2f\r\n", omega * RAD2DEG);
      Serial.printf(">Control[PWM]:%.2f\r\n", u);
      Serial.printf(">Control_no_sat[PWM]:%.2f\r\n", u_uns);
      Serial.printf(">u_grav[PWM]:%.2f\r\n", u_grav);
      Serial.printf(">u_hinf[PWM]:%.2f\r\n", u_hinf);
    }
  }
}
