#include "Hinf.h"
#include "Hinf_coefs.h"
#include "Motor.h"
#include "Sensores.h"
#include "Serial_reader.h"

#include <Arduino.h>
#include <math.h>

namespace
{
constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;
constexpr double RAD2DEG = 180.0 / 3.14159265358979323846;

static_assert(HINF_N >= 1, "HINF_N debe ser >= 1");
static_assert(HINF_NU == 1 || HINF_NU == 2,
              "HINF_NU debe ser 1 (solo AS5600) o 2 (AS5600 + BMI160)");

// Limites de actuacion
constexpr double U_MIN = 0.0;
constexpr double U_MAX = 95.0;          // Tope inicial de seguridad [% PWM]

// Telemetria Teleplot diezmada a ~30 ms (independiente de HINF_TS_S)
constexpr int TELEM_DIV = (HINF_TS_US >= 30000UL) ? 1 : static_cast<int>(30000UL / HINF_TS_US);

// Estado interno del controlador (aislado en namespace anonimo)
double x[HINF_N] = {};
double rPrevRad = 0.0;
double rFfDeg = 0.0;
double omega = 0.0;
double prevThetaDeg = 0.0;

uint32_t lastTick = 0;
uint32_t maxExecUs = 0;
uint32_t gyroErr = 0;
int telemCount = 0;

bool initialized = false;
bool prevValid = false;

double interpFeedforward(double angDeg)
{
    if (angDeg <= UFF_ANG_DEG[0])
    {
        return UFF_PWM[0];
    }
    if (angDeg >= UFF_ANG_DEG[UFF_N - 1])
    {
        return UFF_PWM[UFF_N - 1];
    }
    for (int i = 0; i < UFF_N - 1; ++i)
    {
        if (angDeg <= UFF_ANG_DEG[i + 1])
        {
            const double span = UFF_ANG_DEG[i + 1] - UFF_ANG_DEG[i];
            if (span <= 0.0)
            {
                return UFF_PWM[i];
            }
            const double frac = (angDeg - UFF_ANG_DEG[i]) / span;
            return UFF_PWM[i] + frac * (UFF_PWM[i + 1] - UFF_PWM[i]);
        }
    }
    return UFF_PWM[UFF_N - 1];
}
}  // namespace

void Hinf::Reset()
{
    for (int i = 0; i < HINF_N; ++i)
    {
        x[i] = 0.0;
    }
    rPrevRad = 0.0;
    rFfDeg = 0.0;
    omega = 0.0;
    prevThetaDeg = 0.0;

    lastTick = 0;
    maxExecUs = 0;
    gyroErr = 0;
    telemCount = 0;

    initialized = false;
    prevValid = false;

    stopMotor();
}

void Hinf::Run(bool motorHabilitado)
{
    if (!initialized)
    {
        const double theta0 = static_cast<double>(readAngle());
        const double theta0Deg = theta0 * RAD2DEG;
        rPrevRad = theta0;
        rFfDeg = theta0Deg;
        prevThetaDeg = theta0Deg;
        prevValid = false;
        telemCount = 0;
        maxExecUs = 0;
        lastTick = micros();
        initialized = true;

        Serial.printf(
            "%s | orden=%d | entradas=%d (%s) | Ts=%.1f ms | FF=%s | Umax=%.0f%%\r\n",
            motorHabilitado ? "H-inf ACTIVO" : "H-inf EN SECO (motor apagado)",
            HINF_N,
            HINF_NU,
            (HINF_NU == 1) ? "AS5600" : "AS5600+BMI160",
            HINF_TS_S * 1000.0,
            (HINF_UFF_GAIN != 0.0) ? "ON" : "OFF",
            U_MAX);
        return;
    }

    const uint32_t nowUs = micros();
    if (static_cast<uint32_t>(nowUs - lastTick) < HINF_TS_US)
    {
        return;
    }
    if (static_cast<uint32_t>(nowUs - lastTick) > 2UL * HINF_TS_US)
    {
        lastTick = nowUs;
    }
    else
    {
        lastTick += HINF_TS_US;
    }

    const uint32_t t0Us = micros();

    // 1. Medicion de sensores (AS5600 siempre; BMI160 en cada ciclo solo si HINF_NU == 2)
    const double theta = static_cast<double>(readAngle());
    const double thetaDeg = theta * RAD2DEG;

    if (HINF_NU >= 2)
    {
        if (!readGyroRadPerSec(omega))
        {
            ++gyroErr;
        }
    }

    // 2. Referencia desde Serial_reader y filtro opcional para feedforward
    const SystemCommandState st = serial_reader_get_state();
    const double rTheta = trajectory_update(HINF_TS_S, thetaDeg);
    const double rDeg = rTheta * RAD2DEG;
    const double rOmega = (st.trajMode == TRAJ_RAMP) ? ((rTheta - rPrevRad) / HINF_TS_S) : 0.0;
    rPrevRad = rTheta;

    if (HINF_TAU_FF_S > 0.0)
    {
        rFfDeg += (HINF_TS_S / (HINF_TAU_FF_S + HINF_TS_S)) * (rDeg - rFfDeg);
    }
    else
    {
        rFfDeg = rDeg;
    }

    // 3. Ley de control H-infinito en espacio de estados discreto (estilo C_Hinf.m):
    //    du[k] = C_d * x[k] + D_d * e[k]
    const double e[2] = {rTheta - theta, rOmega - omega};

    double du = 0.0;
    for (int j = 0; j < HINF_NU; ++j)
    {
        du += HINF_DD[j] * e[j];
    }
    for (int i = 0; i < HINF_N; ++i)
    {
        du += HINF_CD[i] * x[i];
    }

    const double u_ff = (HINF_UFF_GAIN != 0.0) ? (HINF_UFF_GAIN * interpFeedforward(rFfDeg)) : 0.0;
    const double u_uns = u_ff + du;

    if (!isfinite(u_uns))
    {
        stopMotor();
        for (int i = 0; i < HINF_N; ++i)
        {
            x[i] = 0.0;
        }
        Serial.println("[!] Hinf: salida no finita (NaN/Inf), motor detenido y estados reiniciados.");
        return;
    }

    double u = u_uns;
    if (u > U_MAX)
    {
        u = U_MAX;
    }
    if (u < U_MIN)
    {
        u = U_MIN;
    }
    const bool sat = (u_uns > U_MAX) || (u_uns < U_MIN);

    // 4. Actuacion inmediata antes de actualizar estados/telemetria
    if (motorHabilitado)
    {
        const int pwmVal = constrain(static_cast<int>(lround(u * 2.55)), 0, 255);
        setMotorPWM(pwmVal);
    }
    else
    {
        stopMotor();
    }

    // 5. Actualizacion de estados: x[k+1] = A_d * x[k] + B_d * e[k]
    double xn[HINF_N];
    for (int i = 0; i < HINF_N; ++i)
    {
        double acc = 0.0;
        for (int j = 0; j < HINF_N; ++j)
        {
            acc += HINF_AD[i][j] * x[j];
        }
        for (int j = 0; j < HINF_NU; ++j)
        {
            acc += HINF_BD[i][j] * e[j];
        }
        xn[i] = acc;
    }

    if (!sat || !st.antiWindupEnabled)
    {
        for (int i = 0; i < HINF_N; ++i)
        {
            x[i] = xn[i];
        }
    }
    else
    {
        double du_n = 0.0;
        for (int j = 0; j < HINF_NU; ++j)
        {
            du_n += HINF_DD[j] * e[j];
        }
        for (int i = 0; i < HINF_N; ++i)
        {
            du_n += HINF_CD[i] * xn[i];
        }
        if ((u_uns > U_MAX && du_n < du) || (u_uns < U_MIN && du_n > du))
        {
            for (int i = 0; i < HINF_N; ++i)
            {
                x[i] = xn[i];
            }
        }
    }

    const uint32_t execUs = static_cast<uint32_t>(micros() - t0Us);
    if (execUs > maxExecUs)
    {
        maxExecUs = execUs;
    }

    // 6. Telemetria diezmada (~30 ms) para Teleplot
    ++telemCount;
    if (telemCount >= TELEM_DIV)
    {
        telemCount = 0;
        if (st.teleplotEnabled)
        {
            if (HINF_NU == 1)
            {
                if (!readGyroRadPerSec(omega))
                {
                    ++gyroErr;
                }
            }
            Serial.printf(">Referencia[°]:%.2f\r\n", rDeg);
            Serial.printf(">Angulo[°]:%.2f\r\n", thetaDeg);
            Serial.printf(">Error[°]:%.2f\r\n", e[0] * RAD2DEG);
            Serial.printf(">V_ang[deg/s]:%.2f\r\n", omega * RAD2DEG);
            Serial.printf(">Control[PWM]:%.2f\r\n", u);
            Serial.printf(">Control_no_sat[PWM]:%.2f\r\n", u_uns);
            Serial.printf(">u_ff[PWM]:%.2f\r\n", u_ff);

            if (!motorHabilitado)
            {
                const double dtTelem = static_cast<double>(TELEM_DIV) * HINF_TS_S;
                const double dthNum = prevValid ? (thetaDeg - prevThetaDeg) / dtTelem : 0.0;
                prevThetaDeg = thetaDeg;
                prevValid = true;
                Serial.printf(">dth_num[deg/s]:%.2f\r\n", dthNum);
                Serial.printf(">exec_us:%lu\r\n", static_cast<unsigned long>(maxExecUs));
            }
        }
        else
        {
            prevValid = false;
        }
        maxExecUs = 0;
    }
}
