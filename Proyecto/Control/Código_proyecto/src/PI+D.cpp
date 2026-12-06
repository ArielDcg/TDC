#include "PI+D.h"
#include "Motor.h"
#include "Sensores.h"
#include "Serial_reader.h"

namespace
{
    struct PI_DGains
    {
        double Kp;
        double Ki;
        double Kd;
        double N;
    };

    // PI+D Opcion 1: C1(s) = 40(s+3.75)/s ; C2(s) = 800 s/(s+80)  (N = 80)
    // PI+D Equilibrado-172: C1(s) = 100(s+1.4)/s ; C2(s) = 1400 s/(s+100)
    constexpr PI_DGains GAINS_EQUILIBRADO_172 = {100.0, 140.0, 14.0, 100.0};

    // PI+D Opcion A: C1(s) = 18(s+10)/s ; C2(s) = 640 s/(s+80)  (0..90 deg, max amortiguamiento)
    constexpr PI_DGains GAINS_OPCION_A = {18.0, 180.0, 8.0, 80.0};

    double Integral = 0.0;
    double Derivada = 0.0;
    double Proporcional = 0.0;
    constexpr uint32_t PI_D_TS_US = 5000UL;  // 200 Hz (Ts = 5 ms)
    constexpr double PI_D_TS_S = 0.005;
    double angle = 0.0;
    double reference = 0.0;
    double error = 0.0;
    double lastError = 0.0;
    double lastAngle = 0.0;  // PI+D: la derivada actua sobre la medicion
    double u = 0.0;
    double lastu = 0.0;
    double last_Derivada = 0.0;
    double lastOmegaRad = 0.0;
    uint32_t lastSampleUs = 0;

    double derivativo(double measurement, double lastMeasurement, double TsSec, double N_val, double Kd_val, double &lastDeriv)
    {
        Derivada = (Kd_val * N_val / (1.0 + N_val * TsSec)) * (measurement - lastMeasurement) +
                   (1.0 / (1.0 + N_val * TsSec)) * lastDeriv;
        lastDeriv = Derivada;
        return Derivada;
    }
}

void PI_D::Reset()
{
    Integral = 0.0;
    Derivada = 0.0;
    last_Derivada = 0.0;
    lastOmegaRad = 0.0;
    lastError = 0.0;
    lastAngle = readAngle();
    u = 0.0;
    lastu = 0.0;
    lastSampleUs = micros();
}

void PI_D::Run(PI_DPreset preset)
{
    const uint32_t nowUs = micros();
    if (static_cast<uint32_t>(nowUs - lastSampleUs) < PI_D_TS_US)
    {
        return;
    }
    if (static_cast<uint32_t>(nowUs - lastSampleUs) > 2UL * PI_D_TS_US)
    {
        lastSampleUs = nowUs;
    }
    else
    {
        lastSampleUs += PI_D_TS_US;
    }

    const PI_DGains& gains =
        (preset == PI_DPreset::OpcionA) ? GAINS_OPCION_A : GAINS_EQUILIBRADO_172;

    angle = readAngle();
    reference = trajectory_update(PI_D_TS_S, angle / ANG_TO_DEG);
    error = reference - angle;

    const SystemCommandState st = serial_reader_get_state();

    // PI+D: C2 actua sobre la velocidad medida (BMI160 directa o derivada filtrada de AS5600)
    if (st.pi_dUseBmi)
    {
        double omegaRad = lastOmegaRad;
        if (readGyroRadPerSec(omegaRad))
        {
            lastOmegaRad = omegaRad;
        }
        Derivada = gains.Kd * lastOmegaRad;
        last_Derivada = Derivada;  // Transferencia suave si se cambia a AS5600 en vivo
    }
    else
    {
        Derivada = derivativo(angle, lastAngle, PI_D_TS_S, gains.N, gains.Kd, last_Derivada);
    }

    Proporcional = gains.Kp * error;

    // Anti-windup por clamping condicional (conmutable desde el menu)
    const double nextIntegral = Integral + gains.Ki * error * PI_D_TS_S;
    const double u_try = Proporcional + nextIntegral - Derivada;
    if (!st.antiWindupEnabled || !((u_try > 100.0 && error > 0.0) || (u_try < 0.0 && error < 0.0)))
    {
        Integral = nextIntegral;
    }

    u = Proporcional + Integral - Derivada;  // u = uC1 - uC2
    lastu = u;

    if (u > 100.0)
    {
        u = 100.0;
    }
    if (u < 0.0)
    {
        u = 0.0;
    }

    // Aplicar PWM de inmediato antes de leer BMI160 o imprimir por Serial
    setMotorPWM(percentToPWM(u));

    lastError = error;
    lastAngle = angle;

    if (st.teleplotEnabled)
    {
        sendTeleplotTelemetry(reference, angle, error, u, lastu);
    }
}
