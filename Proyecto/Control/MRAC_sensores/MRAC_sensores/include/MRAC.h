#pragma once

// Modelo de referencia para registro de datos. Sin interfaz de actuacion.
struct MuestraMRAC {
    double thetaM;
    double omegaM;
    double e1;
    double e2;
};

class MRAC {
public:
    void Reset(double theta, double omega);
    MuestraMRAC Step(double theta, double omega, double ref);
private:
    double xm1 = 0.0;
    double xm2 = 0.0;
};
