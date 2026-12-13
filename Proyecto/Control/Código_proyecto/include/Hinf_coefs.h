// Coeficientes del controlador H-infinito discreto (generados por exportar_Hinf_ESP32.m)
// Orden N = 4 | nu = 1 | tustin Ts = 5.000 ms
#pragma once

#include <cstdint>

constexpr int HINF_N = 4;
constexpr int HINF_NU = 1;
constexpr double HINF_TS_S = 5.000000000000e-03;
constexpr uint32_t HINF_TS_US = 5000UL;

constexpr double HINF_AD[HINF_N][HINF_N] = {
    {9.999970000045e-01, 0.000000000000e+00, 0.000000000000e+00, 0.000000000000e+00},
    {0.000000000000e+00, 8.250093388545e-01, 1.880274240765e-01, 0.000000000000e+00},
    {0.000000000000e+00, -1.880274240765e-01, 8.250093388545e-01, 0.000000000000e+00},
    {0.000000000000e+00, 0.000000000000e+00, 0.000000000000e+00, 4.304306906359e-01}
};

constexpr double HINF_BD[HINF_N][HINF_NU] = {
    {8.001849693876e-02},
    {1.412911926539e+00},
    {-1.211684750041e+00},
    {-2.314713676956e+00}
};

constexpr double HINF_CD[HINF_N] = {1.382150499287e+01, -2.419468486965e+01, 3.446341661927e+02, -3.836917316343e+02};
constexpr double HINF_DD[HINF_NU] = {1.102438836601e+03};
