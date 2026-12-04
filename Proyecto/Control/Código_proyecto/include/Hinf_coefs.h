// Coeficientes del controlador H-infinito discreto (espacio de estados) y LUT experimental.
// Adaptado del flujo de C_Hinf.m del profesor (c2d -> matrices Ad, Bd, Cd, Dd en C).
// Para actualizar este archivo con un nuevo controlador disenado en MATLAB (1 o 2 sensores,
// cualquier orden N), ejecutar:
//   exportar_Hinf_ESP32(K, 0.005)          % ZOH, sin feedforward (ley pura u = C*x + D*e)
//   exportar_Hinf_ESP32(K, 0.005, 'tustin', 1.0, 1.3333)  % con LUT feedforward
//
// Configuracion cargada actualmente (placeholder de Control/Hinfinito.m):
//   gamma = 3.3395, orden original = 4 -> orden final = 2 (residualizacion DC > 150 rad/s)
//   Discretizacion Tustin Ts = 5.0 ms, entradas = 2 ([e_theta, e_omega], canal 2 en 0)
#pragma once

#include <cstdint>

constexpr int HINF_N = 2;              // Orden del controlador (numero de estados x[k])
constexpr int HINF_NU = 2;             // Entradas medidas: 1 = solo AS5600, 2 = AS5600 + BMI160
constexpr double HINF_TS_S = 5.000000000000e-03;
constexpr uint32_t HINF_TS_US = 5000UL;

// Feedforward opcional por tabla experimental (0.0 = ley pura del profesor u = C*x + D*e)
constexpr double HINF_UFF_GAIN = 1.0;
constexpr double HINF_TAU_FF_S = 1.333333333333;  // 0.0 = sin filtro de primer orden

constexpr double HINF_AD[HINF_N][HINF_N] = {
    {9.652641203023e-01, 2.241870049287e-15},
    {0.000000000000e+00, 9.962570180911e-01}
};

constexpr double HINF_BD[HINF_N][HINF_NU] = {
    {3.712580518457e-01, 0.000000000000e+00},
    {8.317215608465e-02, 0.000000000000e+00}
};

constexpr double HINF_CD[HINF_N] = {-1.171160325988e+01, 3.765497012725e+01};
constexpr double HINF_DD[HINF_NU] = {6.480240264501e+01, 0.000000000000e+00};

constexpr int UFF_N = 21;
constexpr double UFF_ANG_DEG[UFF_N] = {8.173500000000e+00, 1.183860000000e+01, 1.491510000000e+01, 1.852690000000e+01, 2.143670000000e+01, 2.426630000000e+01, 2.724550000000e+01, 3.010250000000e+01, 3.282700000000e+01, 3.537550000000e+01, 3.799490000000e+01, 4.092160000000e+01, 4.372550000000e+01, 4.705670000000e+01, 5.008870000000e+01, 5.341990000000e+01, 5.602120000000e+01, 5.909760000000e+01, 6.397484545455e+01, 6.901769393939e+01, 7.669129880952e+01};
constexpr double UFF_PWM[UFF_N] = {1.000000000000e+01, 1.400000000000e+01, 1.800000000000e+01, 2.200000000000e+01, 2.600000000000e+01, 3.000000000000e+01, 3.400000000000e+01, 3.800000000000e+01, 4.200000000000e+01, 4.600000000000e+01, 5.000000000000e+01, 5.400000000000e+01, 5.800000000000e+01, 6.200000000000e+01, 6.600000000000e+01, 7.000000000000e+01, 7.400000000000e+01, 7.800000000000e+01, 8.200000000000e+01, 8.600000000000e+01, 9.000000000000e+01};
