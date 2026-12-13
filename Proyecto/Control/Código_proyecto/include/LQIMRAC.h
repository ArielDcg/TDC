#pragma once

class LQIMRAC {
public:
    // Recalcula LQI, modelo de referencia ZOH y matriz de Lyapunov.
    // Se ejecuta al primer Reset; devuelve false si el diseño no es válido.
    bool Configure();

    // Reinicia estados y ganancias adaptativas a las ganancias LQI nominales.
    void Reset();

    // motorEnabled=false ejecuta el modelo/telemetría sin accionar ni adaptar.
    void Run(
        bool motorEnabled = true,
        bool sigmaEnabled = false,
        bool filterEnabled = false
    );

    bool IsConfigured() const { return configured_; }

private:
    double kBase_[3] = {0.0, 0.0, 0.0};
    double k_[3] = {0.0, 0.0, 0.0};

    double am_[3][3] = {};
    double ad_[3][3] = {};
    double bd_[3] = {};
    double p_[3][3] = {};
    double pb_[3] = {};

    double xm_[3] = {0.0, 0.0, 0.0};
    double xi_ = 0.0;
    double lastIntegralError_ = 0.0;

    unsigned long lastSampleUs_ = 0;
    bool configured_ = false;
    bool initialized_ = false;

    // Estado del filtro de la señal de control
    double uFiltered_ = 0.0;

    bool filterInitialized_ = false;
};
