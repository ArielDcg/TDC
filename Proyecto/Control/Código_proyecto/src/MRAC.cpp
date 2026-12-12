#include "MRAC.h"
#include "Motor.h"
#include "Sensores.h"
#include "Serial_reader.h"
#include <math.h>

namespace {
// El BMI160 del firmware está configurado a 200 Hz; se mantiene Ts = 5 ms.
constexpr uint32_t MRAC_TS_US = 5000UL;
constexpr double MRAC_TS_S = 0.005;
constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;

// Punto de linealización y entrada de equilibrio, según Proyecto/MRAC.m.
constexpr double THETA0_RAD = 50.0 * DEG2RAD;
constexpr double U0_PWM =
    (0.030 * 9.81 * 40.67e-3 * 0.766044443118978) /
    (0.135 * 9.2568e-4);  // 73.370884 % de PWM

// Modelo de referencia discretizado por ZOH para Ts = 5 ms.
// Am = Ass - Bss*Klqr; Bm = Bss*Kfiltro.
constexpr double AD11 = 0.999132989598;
constexpr double AD12 = 0.004856911420;
constexpr double AD21 = -0.343446863000;
constexpr double AD22 = 0.943026825000;
constexpr double BD1  = 0.000867010402;
constexpr double BD2  = 0.343446863000;

// P*B de la ecuación de Lyapunov Am'*P + P*Am = -I.
// Estos valores corresponden a los parámetros de Proyecto/MRAC.m.
constexpr double PB1 = 0.007224175;
constexpr double PB2 = 0.044847254;

// Tasas de adaptación originales de MATLAB.
constexpr double GAMMA_X1 = 1000.0;
constexpr double GAMMA_X2 = 300.0;
constexpr double GAMMA_F  = 100000.0;

// Ganancias iniciales obtenidas del LQR.
constexpr double K1_INIT = 7.64657315;
constexpr double K2_INIT = 7.71898651;
constexpr double KF_INIT = 69.21205490;

// Proyección numérica de seguridad (no forma parte de la ley MRAC de MATLAB).
constexpr double K1_MIN = -50.0, K1_MAX = 200.0;
constexpr double K2_MIN = 0.0,   K2_MAX = 80.0;
constexpr double KF_MIN = 0.0,   KF_MAX = 250.0;

// Estado del modelo de referencia en coordenadas de desviación:
// xm = [theta_m - theta_0, omega_m].
double xm1 = 0.0;
double xm2 = 0.0;

double k1 = K1_INIT;
double k2 = K2_INIT;
double kf = KF_INIT;
uint32_t lastSampleUs = 0;
bool initialized = false;
}  // namespace

void MRAC::Reset() {
  const double theta = static_cast<double>(readAngle());

  double omega = 0.0;
  if (!readGyroRadPerSec(omega) || !isfinite(omega)) {
    omega = 0.0;
  }

  xm1 = isfinite(theta) ? (theta - THETA0_RAD) : 0.0;
  xm2 = omega;

  k1 = K1_INIT;
  k2 = K2_INIT;
  kf = KF_INIT;

  lastSampleUs = micros();
  initialized = true;
}

void MRAC::Run(bool motorEnabled) {
  if (!initialized) {
    Reset();
  }

  const uint32_t nowUs = micros();
  const uint32_t elapsedUs = static_cast<uint32_t>(nowUs - lastSampleUs);
  if (elapsedUs < MRAC_TS_US) {
    return;
  }

  // Si hubo una demora grande, re-sincronizar el reloj sin simular muestras perdidas.
  if (elapsedUs > 2UL * MRAC_TS_US) {
    lastSampleUs = nowUs;
  } else {
    lastSampleUs += MRAC_TS_US;
  }

  // Adquisición de estados: theta [rad], omega [rad/s].
  const double theta = static_cast<double>(readAngle());
  double omega = 0.0;
  if (!readGyroRadPerSec(omega) || !isfinite(omega)) {
    // No usar indefinidamente una velocidad antigua en una ley de realimentación.
    stopMotor();
    return;
  }

  if (!isfinite(theta)) {
    stopMotor();
    return;
  }

  // trajectory_update recibe el ángulo actual en grados y devuelve la referencia en radianes.
  const double refRad = trajectory_update(MRAC_TS_S, theta / ANG_TO_DEG);

  // Estados de la planta en coordenadas incrementales alrededor de 50 grados.
  const double x1 = theta - THETA0_RAD;
  const double x2 = omega;
  const double rho = refRad - THETA0_RAD;

  // Error e = xm - x, usando el estado del modelo en el instante k.
  const MuestraMRAC muestra{
      xm1 + THETA0_RAD,
      xm2,
      xm1 - x1,
      xm2 - x2};

  // Ley de control: u = u0 - Kx*x + Kr*rho.
  const double uRaw = U0_PWM - k1 * x1 - k2 * x2 + kf * rho;
  if (!isfinite(uRaw)) {
    stopMotor();
    return;
  }

  const double uSat = constrain(uRaw, 0.0, 100.0);
  const bool saturated = (uRaw > 100.0) || (uRaw < 0.0);

  if (motorEnabled) {
    setMotorPWM(percentToPWM(uSat));
  } else {
    stopMotor();
  }

  // Configuración serial compartida con la tarea de consola.
  const SystemCommandState st = serial_reader_get_state();

  // En modo EN SECO no se adapta: la planta real no recibe la acción de control.
  // ma OFF congela las ganancias actuales y permite probar el LQR fijo.
  const bool adaptationEnabled = motorEnabled && st.mracAdaptationEnabled;
  const double gammaScale = st.mracGammaScale;

  // Anti-windup adaptativo condicional: congela la adaptación cuando hay saturación.
  if (adaptationEnabled && (!st.antiWindupEnabled || !saturated)) {
    const double sigma = muestra.e1 * PB1 + muestra.e2 * PB2;

    k1 = constrain(
        k1 + MRAC_TS_S * (-gammaScale * GAMMA_X1 * x1 * sigma),
        K1_MIN, K1_MAX);
    k2 = constrain(
        k2 + MRAC_TS_S * (-gammaScale * GAMMA_X2 * x2 * sigma),
        K2_MIN, K2_MAX);
    kf = constrain(
        kf + MRAC_TS_S * (gammaScale * GAMMA_F * rho * sigma),
        KF_MIN, KF_MAX);
  }

  // Modelo de referencia: xm[k+1] = Ad*xm[k] + Bd*rho[k].
  const double next1 = AD11 * xm1 + AD12 * xm2 + BD1 * rho;
  const double next2 = AD21 * xm1 + AD22 * xm2 + BD2 * rho;
  xm1 = next1;
  xm2 = next2;

  if (st.teleplotEnabled) {
    const double errTrack = refRad - theta;
    sendTeleplotTelemetry(
        refRad, theta, errTrack, motorEnabled ? uSat : 0.0, uRaw);

    static uint32_t lastMracTelemetryMs = 0;
    const uint32_t nowMs = millis();
    if (static_cast<uint32_t>(nowMs - lastMracTelemetryMs) >= TELEPLOT_INTERVAL_MS) {
      lastMracTelemetryMs = nowMs;
      Serial.printf(
          ">MRAC_ThetaM[deg]:%.2f\r\n"
          ">MRAC_k1:%.5f\r\n"
          ">MRAC_k2:%.5f\r\n"
          ">MRAC_kf:%.5f\r\n"
          ">MRAC_e1[rad]:%.5f\r\n"
          ">MRAC_e2[rad_s]:%.5f\r\n"
          ">MRAC_Adapt:%.0f\r\n",
          muestra.thetaM / DEG2RAD,
          k1, k2, kf,
          muestra.e1, muestra.e2,
          adaptationEnabled ? 1.0 : 0.0);
    }
  }
}
