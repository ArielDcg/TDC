#include "PID.h"
#include "Motor.h"
#include "Sensores.h"

namespace
{
    double Integral = 0;
    double Derivada = 0;
    double Proporcional = 0;
    double Ts = 5;
    double angle = 0;
    double error = 0;
    double lastError = 0;
    double u = 0;
    double lastu = 0;
    double last_Samble_time = 0;
    double reference = 60 * ANG_TO_DEG;
    double N = 500;
    double last_Derivada = 0;
}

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

namespace
{
    double derivativo(double error, double lastError, double Ts, double N, double Kd, double &last_Derivada)
    {
        Derivada = (Kd * N / (1.0 + N * Ts)) * (error - lastError) + (1.0 / (1.0 + N * Ts)) * last_Derivada;
        last_Derivada = Derivada;
        return Derivada;
    }
}

void PID::Run()
{
    if (millis() - last_Samble_time >= Ts)
    {
        angle = readAngle();
        error = reference - angle;

        Integral += Ki * error * (Ts / 1000.0);

        Derivada = derivativo(error, lastError, Ts / 1000.0, N, Kd, last_Derivada);

        Proporcional = Kp * error;

        u = Proporcional + Integral + Derivada;
        lastu = u;

        if (u > 100)
        {
            u = 100;
        }

        if (u < 0)
        {
            u = 0;
        }

        lastError = error;

        if (millis() - last_sample_bmi >= GYRO_SAMPLE_INTERVAL_MS)
        {
            uint8_t gyroData[6];

            if (readBMI160Registers(BMI160_GYRO_DATA_REG, gyroData, sizeof(gyroData)))
            {
                const uint16_t rawGyroZ =
                    static_cast<uint16_t>(gyroData[4]) |
                    (static_cast<uint16_t>(gyroData[5]) << 8);
                const int16_t gyroZ = static_cast<int16_t>(rawGyroZ);
                Serial.printf(">V_ang[deg/s]:%.2f\r\n", gyroZ * GYRO_DEG_PER_COUNT);
            }
            else
            {
                Serial.println(">Error:lectura gyro BMI160");
            }

            last_sample_bmi = millis();
        }

        Serial.printf(">Referencia[°]:%.2f\r\n", reference / ANG_TO_DEG);
        Serial.printf(">Angulo[°]:%.2f\r\n", angle / ANG_TO_DEG);
        Serial.printf(">Error[°]:%.2f\r\n", error / ANG_TO_DEG);
        Serial.printf(">Control[PWM]:%.2f\r\n", u);
        Serial.printf(">Control_no_sat[PWM]:%.2f\r\n", lastu);

        setMotorPWM(percentToPWM(u));
        last_Samble_time = millis();
    }
}