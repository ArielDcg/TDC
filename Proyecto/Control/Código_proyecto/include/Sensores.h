
#pragma once

#include <DFRobot_BMI160.h>
#include "AS5600.h"
#include <Wire.h>

#define SDA_PIN 21
#define SCL_PIN 22

constexpr int8_t BMI160_ADDR = 0x68;
constexpr uint8_t BMI160_GYRO_CONFIG_REG = 0x42;
constexpr uint8_t BMI160_GYRO_RANGE_REG = 0x43;
constexpr uint8_t BMI160_GYRO_DATA_REG = 0x0C;
constexpr uint32_t GYRO_SAMPLE_INTERVAL_MS = 5;
constexpr unsigned long TELEPLOT_INTERVAL_MS = 30;
constexpr double GYRO_DEG_PER_COUNT = 1.0 / 32.8;
constexpr double GYRO_SIGN = -1.0;  // Signo alineado con +d(theta)/dt del AS5600
constexpr double ANG_TO_DEG = 3.14159 / 180.0;
constexpr float ANGLE_OFFSET = (173.16 + 9.65) * ANG_TO_DEG;

extern uint32_t last_sample_bmi;

void Sensors_Setup();
float readAngle();
bool readBMI160Registers(uint8_t reg, uint8_t *data, size_t length);
bool writeBMI160Register(uint8_t reg, uint8_t value);
bool configureBMI160Gyro();
void calibrateGyroBias();
double getGyroBiasDegPerSec();
bool readGyroDegPerSec(double &omegaDegPerSec);
bool readGyroRadPerSec(double &omegaRadPerSec);
void sendTeleplotTelemetry(double refRad, double angleRad, double errorRad, double uSat, double uRaw);