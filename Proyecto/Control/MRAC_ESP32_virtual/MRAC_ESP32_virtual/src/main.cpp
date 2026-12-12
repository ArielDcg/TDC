#include "MRAC.h"
#include "Motor.h"
#include "Sensores.h"
#include "Serial_reader.h"
#include <math.h>

namespace
{
    constexpr uint32_t MRAC_TS_US = 2000UL;  // 500 Hz (Ts = 2 ms, igual que Proyecto/MRAC.m)
    constexpr double MRAC_TS_S = 0.002;
    constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;

    // Punto de linealizacion y equilibrio nominal (Proyecto/MRAC.m)
    constexpr double THETA0_RAD = 50.0 * DEG2RAD;
    constexpr double U0_PWM = (0.030 * 9.81 * 40.67e-3 * 0.766044443118978) / (0.135 * 9.2568e-4); // ~73.37 %PWM

    // Modelo de referencia LQR nominal discretizado por ZOH, Ts = 0.002 s (Proyecto/MRAC_discreto.m)
    constexpr double AD11 = 0.999859660158;
    constexpr double AD12 = 0.0019769800627;
    constexpr double AD21 = -0.139798226231;
    constexpr double AD22 = 0.977021942994;
    constexpr double BD1  = 0.000140339842421;
    constexpr double BD2  = 0.139798226231;
    // Entrada de deficit de saturacion (uSat - uRaw) al modelo de referencia (anti-windup)
    constexpr double BDU1 = 2.02767917565e-06;
    constexpr double BDU2 = 0.00201985371531;

    // Ley de adaptacion directa de Lyapunov (Proyecto/MRAC.m y replay_MRAC.m)
    constexpr double GAMMA_X1 = 1000.0;
    constexpr double GAMMA_X2 = 300.0;
    constexpr double GAMMA_F  = 100000.0;
    constexpr double PB1      = 0.007224175;
    constexpr double PB2      = 0.044847254;

    // Ganancias iniciales nominales (Klqr0, Kfiltro0)
    constexpr double K1_INIT = 7.64657315;
    constexpr double K2_INIT = 7.71898651;
    constexpr double KF_INIT = 69.21205490;

    // Limites de proyeccion de seguridad para evitar divergencia numerica
    constexpr double K1_MIN = -50.0,  K1_MAX = 200.0;
    constexpr double K2_MIN = 0.0,    K2_MAX = 80.0;
    constexpr double KF_MIN = 0.0,    KF_MAX = 250.0;

    double xm1 = 0.0;
    double xm2 = 0.0;
    double k1 = K1_INIT;
    double k2 = K2_INIT;
    double kf = KF_INIT;
    double lastOmegaRad = 0.0;
    uint32_t lastSampleUs = 0;
    bool initialized = false;
}

void MRAC::Reset()
{
    const double theta = readAngle();
    double omega = 0.0;
    if (!readGyroRadPerSec(omega) || !isfinite(omega))
    {
        omega = 0.0;
    }
    lastOmegaRad = omega;
    xm1 = isfinite(theta) ? (theta - THETA0_RAD) : 0.0;
    xm2 = omega;
    k1 = K1_INIT;
    k2 = K2_INIT;
    kf = KF_INIT;
    lastSampleUs = micros();
    initialized = true;
}

void MRAC::Run(bool motorEnabled)
{
    if (!initialized)
    {
        Reset();
    }

    const uint32_t nowUs = micros();
    if (static_cast<uint32_t>(nowUs - lastSampleUs) < MRAC_TS_US)
    {
        return;
    }
    if (static_cast<uint32_t>(nowUs - lastSampleUs) > 2UL * MRAC_TS_US)
    {
        lastSampleUs = nowUs;
    }
    else
    {
        lastSampleUs += MRAC_TS_US;
    }

    const double theta = readAngle();
    double omega = lastOmegaRad;
    if (readGyroRadPerSec(omega) && isfinite(omega))
    {
        lastOmegaRad = omega;
    }
    else
    {
        omega = lastOmegaRad;
    }

    if (!isfinite(theta) || !isfinite(omega))
    {
        stopMotor();
        return;
    }

    const double refRad = trajectory_update(MRAC_TS_S, theta / ANG_TO_DEG);
    const double x1 = theta - THETA0_RAD;
    const double x2 = omega;
    const double rho = refRad - THETA0_RAD;

    // Salida del modelo de referencia y error e = xm - x en instante k
    const MuestraMRAC muestra{
        xm1 + THETA0_RAD,
        xm2,
        xm1 - x1,
        xm2 - x2
    };

    // Ley de control MRAC directo: u = u0 - k1*(theta - theta0) - k2*omega + kf*(ref - theta0)
    const double uRaw = U0_PWM - k1 * x1 - k2 * x2 + kf * rho;
    double uSat = uRaw;
    if (uSat > 100.0) uSat = 100.0;
    if (uSat < 0.0)   uSat = 0.0;

    if (motorEnabled)
    {
        setMotorPWM(percentToPWM(uSat));
    }
    else
    {
        stopMotor();
    }

    // Actualizacion de ganancias adaptativas (Euler + proyeccion). No se congelan
    // en saturacion: el anti-windup actua sobre el modelo de referencia (abajo).
    const SystemCommandState st = serial_reader_get_state();
    {
        const double sigma = muestra.e1 * PB1 + muestra.e2 * PB2;
        k1 = constrain(k1 + MRAC_TS_S * (-GAMMA_X1 * x1 * sigma), K1_MIN, K1_MAX);
        k2 = constrain(k2 + MRAC_TS_S * (-GAMMA_X2 * x2 * sigma), K2_MIN, K2_MAX);
        kf = constrain(kf + MRAC_TS_S * ( GAMMA_F  * rho * sigma), KF_MIN, KF_MAX);
    }

    // Anti-windup: el modelo de referencia "ve" la misma saturacion que la planta,
    // asi el error e = xm - x no acumula lo que el actuador no puede entregar.
    const double deltaU = st.antiWindupEnabled ? (uSat - uRaw) : 0.0;

    // Avanzar modelo de referencia a k + 1
    const double next1 = AD11 * xm1 + AD12 * xm2 + BD1 * rho + BDU1 * deltaU;
    const double next2 = AD21 * xm1 + AD22 * xm2 + BD2 * rho + BDU2 * deltaU;
    xm1 = next1;
    xm2 = next2;

    if (st.teleplotEnabled)
    {
        const double errTrack = refRad - theta;
        sendTeleplotTelemetry(refRad, theta, errTrack, motorEnabled ? uSat : 0.0, uRaw);

        static unsigned long lastMracTp = 0;
        const unsigned long nowMs = millis();
        if (nowMs - lastMracTp >= TELEPLOT_INTERVAL_MS)
        {
            lastMracTp = nowMs;
            Serial.printf(">MRAC_ThetaM[°]:%.2f\r\n>MRAC_k1:%.2f\r\n>MRAC_k2:%.2f\r\n>MRAC_kf:%.2f\r\n",
                          muestra.thetaM / ANG_TO_DEG, k1, k2, kf);
        }
    }
}