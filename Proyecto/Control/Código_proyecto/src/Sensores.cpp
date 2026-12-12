#include "Sensores.h"
#include <math.h>

namespace
{
    DFRobot_BMI160 bmi160;
    AS5600 as5600;
    constexpr double GYRO_DEG2RAD = 3.14159265358979323846 / 180.0;
    double gyroBiasDegPerSec = 0.0;

    bool readRawGyroSignedDegPerSec(double &omegaDegPerSec)
    {
        uint8_t gyroData[6];
        if (!readBMI160Registers(BMI160_GYRO_DATA_REG, gyroData, sizeof(gyroData)))
        {
            return false;
        }
        const uint16_t rawGyroZ =
            static_cast<uint16_t>(gyroData[4]) |
            (static_cast<uint16_t>(gyroData[5]) << 8);
        const int16_t gyroZ = static_cast<int16_t>(rawGyroZ);
        omegaDegPerSec = GYRO_SIGN * static_cast<double>(gyroZ) * GYRO_DEG_PER_COUNT;
        return true;
    }
}

uint32_t last_sample_bmi = 0;

void Sensors_Setup()
{

    delay(1000);
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);

    Serial.println();
    if (!as5600.isConnected())
    {
        Serial.println("AS5600 no detectado (0x36)");
    }
    else
    {
        Serial.println("AS5600 OK");
    }

    if (bmi160.softReset() != BMI160_OK)
    {
        Serial.println("Reset BMI160 fallo");
        while (1)
            delay(1000);
    }
    if (bmi160.I2cInit(BMI160_ADDR) != BMI160_OK)
    {
        Serial.println("Init BMI160 fallo");
        while (1)
            delay(1000);
    }
    Serial.println("BMI160 OK");
    if (!configureBMI160Gyro())
    {
        Serial.println("Config gyro BMI160 fallo");
        while (1)
            delay(1000);
    }
    Serial.println("BMI160 gyro: 200 Hz, filtro OSR4 (~18.4 Hz), rango +/-1000 grados/s");
    calibrateGyroBias();
    Serial.println();
    last_sample_bmi = millis();
}

float readAngle()
{
    float ang = as5600.rawAngle() * AS5600_RAW_TO_RADIANS - ANGLE_OFFSET;
    // Evita salto de 360->0 del AS5600 cerca de 177 deg (rango continuo [-90, +270] deg)
    if (ang < -1.57079632679f)
    {
        ang += 6.28318530718f;
    }
    return ang;
}

bool readBMI160Registers(uint8_t reg, uint8_t *data, size_t length)
{
    Wire.beginTransmission(static_cast<uint8_t>(BMI160_ADDR));
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0 ||
        Wire.requestFrom(static_cast<uint8_t>(BMI160_ADDR), length) != length)
    {
        return false;
    }

    for (size_t i = 0; i < length; ++i)
    {
        if (!Wire.available())
        {
            return false;
        }
        data[i] = static_cast<uint8_t>(Wire.read());
    }
    return true;
}

bool writeBMI160Register(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(static_cast<uint8_t>(BMI160_ADDR));
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool configureBMI160Gyro()
{
    uint8_t configRange[2];
    if (!readBMI160Registers(BMI160_GYRO_CONFIG_REG, configRange, sizeof(configRange)))
    {
        return false;
    }

    // ODR = 200 Hz (coincide con Ts = 5 ms) + filtro interno OSR4 (-3 dB ~ 18.4 Hz)
    const uint8_t gyroConfig = static_cast<uint8_t>(
        (configRange[0] & ~(BMI160_GYRO_BW_MASK | BMI160_GYRO_ODR_MASK)) |
        (BMI160_GYRO_BW_OSR4_MODE << 4) |
        BMI160_GYRO_ODR_200HZ);
    const uint8_t gyroRange = static_cast<uint8_t>(
        (configRange[1] & ~BMI160_GYRO_RANGE_MSK) |
        BMI160_GYRO_RANGE_1000_DPS);
    if (!writeBMI160Register(BMI160_GYRO_CONFIG_REG, gyroConfig) ||
        !writeBMI160Register(BMI160_GYRO_RANGE_REG, gyroRange) ||
        !readBMI160Registers(BMI160_GYRO_CONFIG_REG, configRange, sizeof(configRange)))
    {
        return false;
    }

    return (configRange[0] & BMI160_GYRO_ODR_MASK) == BMI160_GYRO_ODR_200HZ &&
           ((configRange[0] & BMI160_GYRO_BW_MASK) >> 4) == BMI160_GYRO_BW_OSR4_MODE &&
           (configRange[1] & BMI160_GYRO_RANGE_MSK) == BMI160_GYRO_RANGE_1000_DPS;
}

void calibrateGyroBias()
{
    delay(60);  // Tiempo de asentamiento del filtro OSR4 a 200 Hz
    constexpr int SAMPLES = 50;
    double sum = 0.0;
    double minVal = 1e9;
    double maxVal = -1e9;
    int valid = 0;

    for (int i = 0; i < SAMPLES; ++i)
    {
        double v = 0.0;
        if (readRawGyroSignedDegPerSec(v))
        {
            sum += v;
            if (v < minVal) minVal = v;
            if (v > maxVal) maxVal = v;
            ++valid;
        }
        delay(5);
    }

    if (valid >= 40)
    {
        const double mean = sum / static_cast<double>(valid);
        const double span = maxVal - minVal;
        if (span < 5.0 && fabs(mean) < 15.0)
        {
            gyroBiasDegPerSec = mean;
            Serial.printf("BMI160 bias calibrado: %.3f deg/s (span=%.2f)\r\n", gyroBiasDegPerSec, span);
            return;
        }
    }

    gyroBiasDegPerSec = 0.0;
    Serial.println("BMI160 bias no calibrado (brazo en movimiento o lectura invalida), bias=0");
}

double getGyroBiasDegPerSec()
{
    return gyroBiasDegPerSec;
}

bool readGyroDegPerSec(double &omegaDegPerSec)
{
    double rawDeg = 0.0;
    if (!readRawGyroSignedDegPerSec(rawDeg))
    {
        return false;
    }
    omegaDegPerSec = rawDeg - gyroBiasDegPerSec;
    return true;
}

bool readGyroRadPerSec(double &omegaRadPerSec)
{
    double omegaDeg = 0.0;
    if (!readGyroDegPerSec(omegaDeg))
    {
        return false;
    }
    omegaRadPerSec = omegaDeg * GYRO_DEG2RAD;
    return true;
}

void sendTeleplotTelemetry(double refRad, double angleRad, double errorRad, double uSat, double uRaw)
{
    static unsigned long last_teleplot_time = 0;
    const unsigned long now = millis();
    if (now - last_teleplot_time < TELEPLOT_INTERVAL_MS)
    {
        return;
    }
    last_teleplot_time = now;

    double omegaDeg = 0.0;
    if (readGyroDegPerSec(omegaDeg))
    {
        Serial.printf(">V_ang[deg/s]:%.2f\r\n", omegaDeg);
    }
    else
    {
        Serial.println(">Error:lectura gyro BMI160");
    }
    last_sample_bmi = now;

    Serial.printf(">Referencia[°]:%.2f\r\n", refRad / ANG_TO_DEG);
    Serial.printf(">Angulo[°]:%.2f\r\n", angleRad / ANG_TO_DEG);
    Serial.printf(">Error[°]:%.2f\r\n", errorRad / ANG_TO_DEG);
    Serial.printf(">Control[PWM]:%.2f\r\n", uSat);
    Serial.printf(">Control_no_sat[PWM]:%.2f\r\n", uRaw);
}
