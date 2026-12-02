#include "Sensores.h"

namespace
{
    DFRobot_BMI160 bmi160;
    AS5600 as5600;
}

uint32_t last_sample_bmi = 0;

void Sensors_Setup()
{

    delay(1000);
    Wire.begin(SDA_PIN, SCL_PIN);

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
    Serial.println("BMI160 gyro: 3200 Hz, rango +/-1000 grados/s");
    Serial.println();
    last_sample_bmi = millis();
}

float readAngle()
{
    return as5600.rawAngle() * AS5600_RAW_TO_RADIANS - ANGLE_OFFSET;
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

    const uint8_t gyroConfig =
        (configRange[0] & 0xF0) | BMI160_GYRO_ODR_3200HZ;
    const uint8_t gyroRange =
        (configRange[1] & 0xF8) | BMI160_GYRO_RANGE_1000_DPS;
    if (!writeBMI160Register(BMI160_GYRO_CONFIG_REG, gyroConfig) ||
        !writeBMI160Register(BMI160_GYRO_RANGE_REG, gyroRange) ||
        !readBMI160Registers(BMI160_GYRO_CONFIG_REG, configRange, sizeof(configRange)))
    {
        return false;
    }

    return (configRange[0] & 0x0F) == BMI160_GYRO_ODR_3200HZ &&
           (configRange[1] & 0x07) == BMI160_GYRO_RANGE_1000_DPS;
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
    last_sample_bmi = now;

    Serial.printf(">Referencia[°]:%.2f\r\n", refRad / ANG_TO_DEG);
    Serial.printf(">Angulo[°]:%.2f\r\n", angleRad / ANG_TO_DEG);
    Serial.printf(">Error[°]:%.2f\r\n", errorRad / ANG_TO_DEG);
    Serial.printf(">Control[PWM]:%.2f\r\n", uSat);
    Serial.printf(">Control_no_sat[PWM]:%.2f\r\n", uRaw);
}
