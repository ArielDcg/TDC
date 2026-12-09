#include "MRAC.h"

namespace {
constexpr double theta0 = 50.0 * 3.14159265358979323846 / 180.0;
// Modelo LQR nominal discretizado por ZOH, Ts = 0.005 s.
constexpr double ad11 = 0.999132989598;
constexpr double ad12 = 0.00485691142;
constexpr double ad21 = -0.343446863;
constexpr double ad22 = 0.943026825;
constexpr double bd1 = 0.000867010402;
constexpr double bd2 = 0.343446863;
}

void MRAC::Reset(double theta, double omega) {
    xm1 = theta - theta0;
    xm2 = omega;
}

MuestraMRAC MRAC::Step(double theta, double omega, double ref) {
    // Salida y error en k, antes de actualizar el modelo a k+1.
    const double rho = ref - theta0;
    MuestraMRAC s{xm1 + theta0, xm2,
                  xm1 - (theta - theta0), xm2 - omega};
    const double next1 = ad11*xm1 + ad12*xm2 + bd1*rho;
    const double next2 = ad21*xm1 + ad22*xm2 + bd2*rho;
    xm1 = next1;
    xm2 = next2;
    return s;
}
