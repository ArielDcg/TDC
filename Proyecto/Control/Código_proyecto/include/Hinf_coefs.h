// Coeficientes del controlador H-infinito discreto (generados desde MATLAB)
// Orden N = 4 (modal: x[0] integrador desacoplado) | nu = 2 (AS5600 + BMI160) | Tustin Ts = 5.0 ms
#pragma once

#include <cstdint>

constexpr int HINF_N = 4;
constexpr int HINF_NU = 2;
constexpr double HINF_TS_S = 5.000000000000e-03;
constexpr uint32_t HINF_TS_US = 5000UL;

constexpr double HINF_AD[HINF_N][HINF_N] = {
    {9.999965000479e-01, 0.000000000000e+00, 0.000000000000e+00, 0.000000000000e+00},
    {0.000000000000e+00, 8.645622373484e-01, 0.000000000000e+00, 0.000000000000e+00},
    {0.000000000000e+00, 0.000000000000e+00, 9.999231982972e-01, 0.000000000000e+00},
    {0.000000000000e+00, 0.000000000000e+00, 0.000000000000e+00, 9.665962835141e-01}
};

constexpr double HINF_BD[HINF_N][HINF_NU] = {
    {8.216391768805e-02, -1.611548787172e-11},
    {7.006564982939e-02, 1.613244466024e-03},
    {7.753768738793e-02, 2.075924634295e-02},
    {1.853712618890e-01, 2.287407301507e-02}
};

constexpr double HINF_CD[HINF_N] = {1.389118662129e+01, -6.905777751105e+01, -1.304904873250e+01, 2.697325874729e+01};
constexpr double HINF_DD[HINF_NU] = {6.658546403346e-01, 7.854783436267e+00};
