#pragma once

#include <Arduino.h>

enum TrajectoryMode : uint8_t
{
    TRAJ_STEP = 0,
    TRAJ_RAMP = 1,
    TRAJ_REPEATING = 2
};

struct SystemCommandState
{
    // 0=STOP; 1=PID; 2/6=PI+D; 3/10=Hinf; 4/9=LQR-MRAC; 5/11/16=LQI-MRAC
    int controllerId;
    double targetRefDeg;       // [0.0 .. 178.0] grados
    TrajectoryMode trajMode;   // TRAJ_STEP, TRAJ_RAMP o TRAJ_REPEATING
    double rampRateDegPerSec;  // velocidad de rampa [deg/s], por defecto 10.0
    bool teleplotEnabled;
    bool antiWindupEnabled;
    bool pi_dUseBmi;
    bool mracAdaptationEnabled; // Compartido por LQR-MRAC (4) y LQI-MRAC (5)
    double mracGammaScale;      // Escala Gamma compartida, rango [0.0, 1.0]
};

void serial_reader_begin(HardwareSerial& serial = Serial, uint32_t baud = 115200);
SystemCommandState serial_reader_get_state();
void serial_reader_process_events();
void serial_reader_force_stop(const char* reason);
void serial_reader_print_menu();
void serial_reader_print_status();
void trajectory_sync_to_angle(double currentAngleDeg);
double trajectory_update(double dtSec, double currentAngleDeg);
