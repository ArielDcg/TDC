#pragma once

#include <Arduino.h>

enum TrajectoryMode : uint8_t
{
    TRAJ_STEP = 0,
    TRAJ_RAMP = 1
};

struct SystemCommandState
{
    int controllerId;          // 0 = Detenido, 1 = PID, 2 = PI+D (Eq-172), 3 = H-inf, 5 = H-inf seco, 6 = PI+D (Opcion A)
    double targetRefDeg;       // [0.0 .. 172.0] grados
    TrajectoryMode trajMode;   // TRAJ_STEP o TRAJ_RAMP
    double rampRateDegPerSec;  // velocidad de rampa [deg/s], por defecto 10.0
    bool teleplotEnabled;      // true = enviar datos Teleplot cuando hay control activo
    bool antiWindupEnabled;    // true = anti-windup condicional activo
    bool pi_dUseBmi;           // true = PI+D usa BMI160 para derivada, false = derivada de AS5600
};

void serial_reader_begin(HardwareSerial& serial = Serial, uint32_t baud = 115200);
SystemCommandState serial_reader_get_state();
void serial_reader_process_events();
void serial_reader_print_menu();
void serial_reader_print_status();
void trajectory_sync_to_angle(double currentAngleDeg);
double trajectory_update(double dtSec, double currentAngleDeg);
