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

// Limites de actuacion y protecciones de seguridad
constexpr double U_MIN = 0.0;
constexpr double U_MAX = 95.0;          // Tope inicial de seguridad [% PWM]
constexpr double ANG_MIN_DEG = -25.0;   // Corte por desconexion del AS5600 (-182.8 deg) o tope inferior
constexpr double ANG_MAX_DEG = 175.0;   // Corte por sobrepaso mecanico

// Signo verificado en los ensayos de friccion (omega = -GyroZ)
constexpr double GYRO_SIGN = -1.0;

// Compensacion de equilibrio por LUT experimental con filtro de 1er orden
constexpr double UFF_GAIN = 1.0;
constexpr double TAU_FF_S = 1.333333333333;  // Alineado con el polo lento -0.75 rad/s de K

// Telemetria Teleplot diezmada cada 6 ciclos (6 * 5 ms = 30 ms)
constexpr int TELEM_DIV = 6;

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
bool fault = false;
bool faultPrinted = false;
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
    fault = false;
    faultPrinted = false;
    prevValid = false;

    stopMotor();
}

void Hinf::Run(bool motorHabilitado)
{
    if (fault)
    {
        stopMotor();
        return;
    }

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
            "%s | orden=%d | Ts=%.1f ms | Umax=%.0f%%\r\n",
            motorHabilitado ? "H-inf ACTIVO" : "H-inf EN SECO (motor apagado)",
            HINF_N,
            HINF_TS_S * 1000.0,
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

    // 1. Medicion de angulo y verificacion de rango seguro
    const double theta = static_cast<double>(readAngle());
    const double thetaDeg = theta * RAD2DEG;
    if (thetaDeg < ANG_MIN_DEG || thetaDeg > ANG_MAX_DEG)
    {
        fault = true;
        stopMotor();
        if (!faultPrinted)
        {
            Serial.printf(
                "[!] FALLA Hinf: angulo fuera de rango seguro (%.1f deg). Envia 0 para rearmar.\r\n",
                thetaDeg);
            faultPrinted = true;
        }
        return;
    }

    uint8_t gyroData[6];
    if (readBMI160Registers(BMI160_GYRO_DATA_REG, gyroData, sizeof(gyroData)))
    {
        const uint16_t rawGyroZ =
            static_cast<uint16_t>(gyroData[4]) |
            (static_cast<uint16_t>(gyroData[5]) << 8);
        const int16_t gyroZ = static_cast<int16_t>(rawGyroZ);
        omega = GYRO_SIGN * static_cast<double>(gyroZ) * GYRO_DEG_PER_COUNT * DEG2RAD;
    }
    else
    {
        ++gyroErr;
    }

    // 2. Referencia desde Serial_reader y filtro de primer orden para feedforward
    const SystemCommandState st = serial_reader_get_state();
    const double rTheta = trajectory_update(HINF_TS_S, thetaDeg);
    const double rDeg = rTheta * RAD2DEG;
    const double rOmega = (st.trajMode == TRAJ_RAMP) ? ((rTheta - rPrevRad) / HINF_TS_S) : 0.0;
    rPrevRad = rTheta;

    rFfDeg += (HINF_TS_S / (TAU_FF_S + HINF_TS_S)) * (rDeg - rFfDeg);

    // 3. Ley de control H-infinito en espacio de estados + compensacion de equilibrio
    const double e0 = rTheta - theta;
    const double e1 = rOmega - omega;

    double du = HINF_DD[0] * e0 + HINF_DD[1] * e1;
    for (int i = 0; i < HINF_N; ++i)
    {
        du += HINF_CD[i] * x[i];
    }

    const double u_ff = UFF_GAIN * interpFeedforward(rFfDeg);
    const double u_uns = u_ff + du;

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

    // 4. Actuacion inmediata antes de imprimir telemetria
    if (motorHabilitado)
    {
        const int pwmVal = constrain(static_cast<int>(lround(u * 2.55)), 0, 255);
        setMotorPWM(pwmVal);
    }
    else
    {
        stopMotor();
    }

    // 5. Actualizacion de estados x[k+1] con anti-windup condicional
    double xn[HINF_N];
    for (int i = 0; i < HINF_N; ++i)
    {
        double acc = HINF_BD[i][0] * e0 + HINF_BD[i][1] * e1;
        for (int j = 0; j < HINF_N; ++j)
        {
            acc += HINF_AD[i][j] * x[j];
        }
        xn[i] = acc;
    }

    if (!sat)
    {
        for (int i = 0; i < HINF_N; ++i)
        {
            x[i] = xn[i];
        }
    }
    else
    {
        double du_n = HINF_DD[0] * e0 + HINF_DD[1] * e1;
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

    // 6. Telemetria diezmada (30 ms) para Teleplot
    ++telemCount;
    if (telemCount >= TELEM_DIV)
    {
        telemCount = 0;
        if (st.teleplotEnabled)
        {
            Serial.printf(">Referencia[°]:%.2f\r\n", rDeg);
            Serial.printf(">Angulo[°]:%.2f\r\n", thetaDeg);
            Serial.printf(">Error[°]:%.2f\r\n", e0 * RAD2DEG);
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
