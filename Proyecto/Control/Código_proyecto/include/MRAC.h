#pragma once

struct MuestraMRAC
{
    double thetaM;
    double omegaM;
    double e1;
    double e2;
};

class MRAC
{
public:
    void Reset();
    void Run(bool motorEnabled = true);
};
