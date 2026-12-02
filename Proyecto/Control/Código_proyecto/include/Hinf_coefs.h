// Coeficientes del controlador H-infinito discreto y tabla de equilibrio experimental
// Basado en el modelo y pesos de Control/Hinfinito.m (augw + hinfsyn):
//   gamma = 3.3395, orden original = 4 -> orden final = 2 (residualizacion DC de modos > 150 rad/s)
//   Discretizacion Tustin Ts = 5.0 ms (lazo discreto con planta ZOH: PM = 51.54 deg, GM = 33.43 dB)
//   LUT feedforward UFF_* obtenida de las curvas experimentales ascendente/descendente de CaracterizacionKuf
#pragma once

#include <cstdint>

constexpr int HINF_N = 2;
constexpr double HINF_TS_S = 5.000000000000e-03;
constexpr uint32_t HINF_TS_US = 5000UL;

constexpr double HINF_AD[HINF_N][HINF_N] = {
    {9.652641203023e-01, 2.241870049287e-15},
    {0.000000000000e+00, 9.962570180911e-01}
};

constexpr double HINF_BD[HINF_N][2] = {
    {3.712580518457e-01, 0.000000000000e+00},
    {8.317215608465e-02, 0.000000000000e+00}
};

constexpr double HINF_CD[HINF_N] = {-1.171160325988e+01, 3.765497012725e+01};
constexpr double HINF_DD[2] = {6.480240264501e+01, 0.000000000000e+00};

constexpr int UFF_N = 21;
constexpr double UFF_ANG_DEG[UFF_N] = {8.173500000000e+00, 1.183860000000e+01, 1.491510000000e+01, 1.852690000000e+01, 2.143670000000e+01, 2.426630000000e+01, 2.724550000000e+01, 3.010250000000e+01, 3.282700000000e+01, 3.537550000000e+01, 3.799490000000e+01, 4.092160000000e+01, 4.372550000000e+01, 4.705670000000e+01, 5.008870000000e+01, 5.341990000000e+01, 5.602120000000e+01, 5.909760000000e+01, 6.397484545455e+01, 6.901769393939e+01, 7.669129880952e+01};
constexpr double UFF_PWM[UFF_N] = {1.000000000000e+01, 1.400000000000e+01, 1.800000000000e+01, 2.200000000000e+01, 2.600000000000e+01, 3.000000000000e+01, 3.400000000000e+01, 3.800000000000e+01, 4.200000000000e+01, 4.600000000000e+01, 5.000000000000e+01, 5.400000000000e+01, 5.800000000000e+01, 6.200000000000e+01, 6.600000000000e+01, 7.000000000000e+01, 7.400000000000e+01, 7.800000000000e+01, 8.200000000000e+01, 8.600000000000e+01, 9.000000000000e+01};
