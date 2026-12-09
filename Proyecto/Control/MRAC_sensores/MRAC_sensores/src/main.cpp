#include <Arduino.h>
#include <math.h>
#include "Sensores.h"
#include "MRAC.h"

// ===== CAMBIAR REFERENCIAS AQUI (solo modelo virtual) =====
constexpr double REF_INICIAL_DEG = 50.0;
constexpr double REF_PRUEBA_1_DEG = 55.0;
constexpr double REF_PRUEBA_2_DEG = 45.0;
constexpr double CAMBIO_1_S = 5.0;
constexpr double CAMBIO_2_S = 10.0;
constexpr double FIN_S = 20.0;
// ========================================================

namespace {
constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;
constexpr uint32_t TS_US = 5000;
MRAC modelo;
uint32_t inicio = 0, ultimo = 0, atrasos = 0;
bool iniciado = false, terminado = false;

double referencia(double t) {
    if (t < CAMBIO_1_S) return REF_INICIAL_DEG * DEG2RAD;
    if (t < CAMBIO_2_S) return REF_PRUEBA_1_DEG * DEG2RAD;
    return REF_PRUEBA_2_DEG * DEG2RAD;
}
}

void setup() {
    Serial.begin(460800);
    // Motor desconectado y sin alimentacion. No se inicializa PWM.
    Sensors_Setup();
    Serial.println("t_s,ref_rad,theta_rad,omega_rad_s,theta_m_rad,omega_m_rad_s,e1_rad,e2_rad_s,atrasos");
}

void loop() {
    if (terminado) return;
    const uint32_t now = micros();
    if (iniciado && uint32_t(now - ultimo) < TS_US) return;
    if (iniciado && uint32_t(now - ultimo) >= 2 * TS_US) {
        // No inventar muestras ni integrar con un periodo incorrecto.
        ++atrasos;
        terminado = true;
        Serial.println("# Registro terminado: atraso de muestreo");
        return;
    }
    const double theta = readAngle();
    double omega = 0.0;
    if (!readGyroRadPerSec(omega) || !isfinite(theta) || !isfinite(omega)) {
        terminado = true;
        Serial.println("# Registro terminado: lectura invalida");
        return;
    }
    if (!iniciado) {
        inicio = ultimo = now;
        modelo.Reset(theta, omega);
        iniciado = true;
    } else {
        ultimo += TS_US;
    }
    const double t = uint32_t(ultimo - inicio) * 1e-6;
    if (t >= FIN_S) {
        terminado = true;
        Serial.println("# Fin del registro");
        return;
    }
    const double ref = referencia(t);
    const MuestraMRAC s = modelo.Step(theta, omega, ref);
    // Registrar cada muestra en formato compacto a 460800 baudios;
    // el registro se detiene si se pierde el periodo de muestreo.
    Serial.printf("%.3f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%lu\n",
                  t, ref, theta, omega, s.thetaM, s.omegaM, s.e1, s.e2,
                  static_cast<unsigned long>(atrasos));
}
