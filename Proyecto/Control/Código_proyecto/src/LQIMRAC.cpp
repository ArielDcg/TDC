#include "LQIMRAC.h"

#include "Motor.h"
#include "Sensores.h"
#include "Serial_reader.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

namespace {
// ============================================================================
// CONFIGURACION EDITABLE DEL LQI-MRAC
// Cambia Q_LQI, R_LQI y GAMMA_LQI y vuelve a compilar/subir el firmware.
// Configure() recalcula K_LQI, Am, (Ad,Bd) por ZOH y P de Lyapunov en la ESP32.
// ============================================================================

// Periodo coherente con BMI160 configurado a 200 Hz.
constexpr uint32_t LQIMRAC_TS_US = 5000UL;
constexpr double LQIMRAC_TS = 0.005;

// Parametros fisicos: deben mantenerse consistentes con Proyecto/MRAC.m.
constexpr double ARM_R = 0.135;
constexpr double ARM_LC = 0.04067;
constexpr double ARM_I = 3.2 * 382.232e-7;
constexpr double ARM_M = 0.030;
constexpr double GRAVITY = 9.81;
constexpr double VISCOUS_B = 6.0 * 0.0041;
constexpr double KUF = 9.2568e-4;
constexpr double THETA0 = 50.0 * 3.14159265358979323846 / 180.0;
constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;
constexpr double RAD2DEG = 180.0 / 3.14159265358979323846;

// Matriz Q del LQI. Q debe ser simetrica y semidefinida positiva.
// Configuracion nominal validada en MATLAB: diag([100, 10, 10]).
constexpr double Q_LQI[3][3] = {
    {100.0, 0.0, 0.0},
    {0.0, 10.0, 0.0},
    {0.0, 0.0, 1000.0}};

// R escalar del LQI. Debe ser estrictamente positivo.
constexpr double R_LQI = 0.1;

// Tasas de adaptacion diagonales (Gamma_A). GammaScale se comparte con el
// MRAC existente mediante los comandos "mrac scale X" / "mg X".
constexpr double GAMMA_LQI[3] = {1000.0, 300.0, 1000.0};

// ====================================================
// CONFIGURACION LQI-MRAC-SIGMA
// ====================================================

// Coeficientes de fuga hacia las ganancias nominales
// Unidades: 1/s
constexpr double SIGMA_LQI[3] = {
    0.005,  // K1
    0.020,  // K2
    0.005   // Ki
};

// Frecuencia de corte del filtro PWM [Hz]
constexpr double PWM_FILTER_FC = 15.0;

// Permite evaluar las mejoras independientemente
constexpr bool SIGMA_FEATURE = true;
constexpr bool FILTER_FEATURE = true;

// Q de Lyapunov: Am'P + P Am = -Qlyap.
constexpr double Q_LYAP[3][3] = {
    {1.0, 0.0, 0.0},
    {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0}};

// Ganancia LQI estabilizante inicial para Kleinman. Corresponde a
// Q=diag([100,10,10]), R=0.1 y los parametros fisicos anteriores.
// Kleinman la utiliza como semilla para recalcular la CARE con Q/R editables.
constexpr double K_SEED[3] = {9.28120858, 7.85961652, -10.0};

// Proyeccion de seguridad para las ganancias adaptativas.
// Ajustar solo despues de observar los rangos en simulacion.
constexpr double K1_MIN = 0.0,   K1_MAX = 100.0;
constexpr double K2_MIN = 0.0,   K2_MAX = 60.0;
constexpr double KI_MIN = -60.0, KI_MAX = 0.0;

constexpr double PWM_MIN = 0.0;
constexpr double PWM_MAX = 100.0;
constexpr int CARE_MAX_ITER = 80;
constexpr double CARE_TOL = 1.0e-9;
constexpr double LYAP_TOL = 1.0e-12;

using Mat3 = double[3][3];
using Vec3 = double[3];

void matVec3(const Mat3 A, const Vec3 x, Vec3 y) {
    Vec3 tmp = {0.0, 0.0, 0.0};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            tmp[i] += A[i][j] * x[j];
    for (int i = 0; i < 3; ++i) y[i] = tmp[i];
}

bool allFinite3(const Mat3 A) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            if (!isfinite(A[i][j])) return false;
    return true;
}

bool isPositiveSemidefinite3(const Mat3 Q) {
    const double tol = 1.0e-10;
    for (int i = 0; i < 3; ++i) {
        if (Q[i][i] < -tol) return false;
    }
    const double minor01 = Q[0][0] * Q[1][1] - Q[0][1] * Q[1][0];
    const double minor02 = Q[0][0] * Q[2][2] - Q[0][2] * Q[2][0];
    const double minor12 = Q[1][1] * Q[2][2] - Q[1][2] * Q[2][1];
    const double det =
        Q[0][0] * (Q[1][1] * Q[2][2] - Q[1][2] * Q[2][1]) -
        Q[0][1] * (Q[1][0] * Q[2][2] - Q[1][2] * Q[2][0]) +
        Q[0][2] * (Q[1][0] * Q[2][1] - Q[1][1] * Q[2][0]);
    return minor01 >= -tol && minor02 >= -tol && minor12 >= -tol && det >= -tol;
}

// Verificacion de Hurwitz para una matriz real 3x3 usando su polinomio
// caracteristico: s^3 + a1*s^2 + a2*s + a3.
bool isHurwitz3(const Mat3 A) {
    const double a1 = -(A[0][0] + A[1][1] + A[2][2]);

    const double a2 =
        (A[0][0] * A[1][1] - A[0][1] * A[1][0]) +
        (A[0][0] * A[2][2] - A[0][2] * A[2][0]) +
        (A[1][1] * A[2][2] - A[1][2] * A[2][1]);

    const double det =
        A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) -
        A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
        A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
    const double a3 = -det;

    return isfinite(a1) && isfinite(a2) && isfinite(a3) &&
           a1 > 1.0e-9 && a2 > 1.0e-9 && a3 > 1.0e-9 &&
           (a1 * a2) > (a3 + 1.0e-10);
}

// Resuelve un sistema lineal 9x9 con pivoteo parcial.
bool solveLinear9(double M[9][10], double x[9]) {
    for (int col = 0; col < 9; ++col) {
        int pivot = col;
        double pivotAbs = fabs(M[col][col]);
        for (int row = col + 1; row < 9; ++row) {
            const double candidate = fabs(M[row][col]);
            if (candidate > pivotAbs) {
                pivotAbs = candidate;
                pivot = row;
            }
        }
        if (!isfinite(pivotAbs) || pivotAbs < 1.0e-14) return false;

        if (pivot != col) {
            for (int j = col; j <= 9; ++j) {
                const double tmp = M[col][j];
                M[col][j] = M[pivot][j];
                M[pivot][j] = tmp;
            }
        }

        const double divisor = M[col][col];
        for (int j = col; j <= 9; ++j) M[col][j] /= divisor;

        for (int row = 0; row < 9; ++row) {
            if (row == col) continue;
            const double factor = M[row][col];
            for (int j = col; j <= 9; ++j)
                M[row][j] -= factor * M[col][j];
        }
    }

    for (int i = 0; i < 9; ++i) {
        x[i] = M[i][9];
        if (!isfinite(x[i])) return false;
    }
    return true;
}

// Resuelve A'P + PA = -W para P (3x3) mediante vectorizacion/Kronecker.
bool solveLyapunov3(const Mat3 A, const Mat3 W, Mat3 P) {
    double M[9][10] = {};
    double solution[9] = {};

    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            const int equation = 3 * i + j;
            for (int k = 0; k < 3; ++k) {
                // (A'P)[i,j] = sum A[k,i] P[k,j]
                M[equation][3 * k + j] += A[k][i];
                // (PA)[i,j] = sum P[i,k] A[k,j]
                M[equation][3 * i + k] += A[k][j];
            }
            M[equation][9] = -W[i][j];
        }
    }

    if (!solveLinear9(M, solution)) return false;

    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            P[i][j] = 0.5 * (solution[3 * i + j] + solution[3 * j + i]);

    return allFinite3(P);
}

// Iteracion de Kleinman para resolver la ecuacion algebraica de Riccati:
// A' S + S A - S B R^-1 B' S + Q = 0; K = R^-1 B' S.
// La semilla K_SEED debe estabilizar el modelo aumentado nominal.
bool solveLqiCare(const Mat3 Aa, const Vec3 Ba, const Mat3 Q, double R,
                  Vec3 Kout, Mat3 S_out) {
    if (!isfinite(R) || R <= 1.0e-9) return false;

    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (!isfinite(Q[i][j]) || fabs(Q[i][j] - Q[j][i]) > 1.0e-9)
                return false;
        }
    }
    if (!isPositiveSemidefinite3(Q)) return false;

    Vec3 K = {K_SEED[0], K_SEED[1], K_SEED[2]};
    Mat3 Acl = {};
    Mat3 W = {};
    Mat3 S = {};
    bool converged = false;

    for (int iter = 0; iter < CARE_MAX_ITER; ++iter) {
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                Acl[i][j] = Aa[i][j] - Ba[i] * K[j];
            }
        }
        if (!isHurwitz3(Acl)) return false;

        // W = Q + K' R K (K es 1x3 y R escalar).
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                W[i][j] = Q[i][j] + K[i] * R * K[j];

        if (!solveLyapunov3(Acl, W, S)) return false;

        Vec3 Knew = {0.0, 0.0, 0.0};
        for (int j = 0; j < 3; ++j) {
            for (int i = 0; i < 3; ++i) Knew[j] += Ba[i] * S[i][j];
            Knew[j] /= R;
        }

        double maxDiff = 0.0;
        for (int j = 0; j < 3; ++j) {
            maxDiff = fmax(maxDiff, fabs(Knew[j] - K[j]));
            K[j] = Knew[j];
        }
        if (maxDiff < CARE_TOL) {
            converged = true;
            break;
        }
    }
    if (!converged) return false;

    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            Acl[i][j] = Aa[i][j] - Ba[i] * K[j];
    if (!isHurwitz3(Acl)) return false;

    // Recalcular S consistente con la ganancia final.
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            W[i][j] = Q[i][j] + K[i] * R * K[j];
    if (!solveLyapunov3(Acl, W, S)) return false;

    for (int i = 0; i < 3; ++i) Kout[i] = K[i];
    memcpy(S_out, S, sizeof(Mat3));
    return true;
}

// Algebra de matrices 4x4 para la exponencial ZOH.
void zero4(double A[4][4]) { memset(A, 0, sizeof(double) * 16); }
void identity4(double A[4][4]) {
    zero4(A);
    for (int i = 0; i < 4; ++i) A[i][i] = 1.0;
}
void multiply4(const double A[4][4], const double B[4][4], double C[4][4]) {
    double tmp[4][4] = {};
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            for (int k = 0; k < 4; ++k)
                tmp[i][j] += A[i][k] * B[k][j];
    memcpy(C, tmp, sizeof(tmp));
}

// Calcula exp([[Am,Bm],[0,0]]*Ts) por serie Taylor con escalamiento y
// cuadrados. Extrae Ad y Bd exactos ZOH a precision numerica de doble.
bool discretizeZoh3(const Mat3 Am, const Vec3 Bm, double Ts,
                    Mat3 Ad, Vec3 Bd) {
    double X[4][4] = {};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) X[i][j] = Am[i][j] * Ts;
        X[i][3] = Bm[i] * Ts;
    }

    double normInf = 0.0;
    for (int i = 0; i < 4; ++i) {
        double rowSum = 0.0;
        for (int j = 0; j < 4; ++j) rowSum += fabs(X[i][j]);
        normInf = fmax(normInf, rowSum);
    }

    int squarings = 0;
    while (normInf > 0.5 && squarings < 20) {
        normInf *= 0.5;
        ++squarings;
    }
    const double divisor = ldexp(1.0, squarings);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            X[i][j] /= divisor;

    double E[4][4], term[4][4];
    identity4(E);
    identity4(term);

    for (int order = 1; order <= 30; ++order) {
        double next[4][4];
        multiply4(term, X, next);
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) {
                term[i][j] = next[i][j] / static_cast<double>(order);
                E[i][j] += term[i][j];
            }

        double maxTerm = 0.0;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                maxTerm = fmax(maxTerm, fabs(term[i][j]));
        if (maxTerm < 1.0e-16) break;
    }

    for (int n = 0; n < squarings; ++n) {
        double squared[4][4];
        multiply4(E, E, squared);
        memcpy(E, squared, sizeof(E));
    }

    for (int i = 0; i < 3; ++i) {
        Bd[i] = E[i][3];
        for (int j = 0; j < 3; ++j) Ad[i][j] = E[i][j];
    }

    for (int i = 0; i < 3; ++i) {
        if (!isfinite(Bd[i])) return false;
        for (int j = 0; j < 3; ++j)
            if (!isfinite(Ad[i][j])) return false;
    }
    return true;
}

}  // namespace

bool LQIMRAC::Configure() {
    // Modelo continuo aumentado del aeropendulo.
    Mat3 Aa = {};
    Vec3 Ba = {0.0, 0.0, 0.0};
    Vec3 Ea = {0.0, 0.0, 1.0};

    const double Igrav = ARM_LC * GRAVITY * ARM_M * cos(THETA0) / ARM_I;
    const double Idamp = VISCOUS_B * ARM_R * ARM_R / ARM_I;
    const double Bmotor = ARM_R * KUF / ARM_I;

    // [Ass 0; -Css 0]
    Aa[0][0] = 0.0;
    Aa[0][1] = 1.0;
    Aa[1][0] = -Igrav;
    Aa[1][1] = -Idamp;
    Aa[2][0] = -1.0;
    Aa[2][1] = 0.0;
    Aa[2][2] = 0.0;

    Ba[0] = 0.0;
    Ba[1] = Bmotor;
    Ba[2] = 0.0;

    // Resolver CARE para las ganancias LQI usando Q_LQI y R_LQI editables.
    Mat3 Q = {};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            Q[i][j] = Q_LQI[i][j];

    Mat3 S = {};
    if (!solveLqiCare(Aa, Ba, Q, R_LQI, kBase_, S)) {
        Serial.println("[LQI-MRAC] ERROR: no se pudo resolver CARE; controlador no habilitado.");
        configured_ = false;
        return false;
    }

    // Am = Aa - Ba*K_LQI.
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            am_[i][j] = Aa[i][j] - Ba[i] * kBase_[j];

    if (!isHurwitz3(am_)) {
        Serial.println("[LQI-MRAC] ERROR: Am no es Hurwitz; controlador no habilitado.");
        configured_ = false;
        return false;
    }

    // P de Lyapunov para Am'P + P Am = -Q_LYAP.
    Mat3 Qlyap = {};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            Qlyap[i][j] = Q_LYAP[i][j];

    if (!solveLyapunov3(am_, Qlyap, p_)) {
        Serial.println("[LQI-MRAC] ERROR: no se pudo resolver Lyapunov.");
        configured_ = false;
        return false;
    }

    // PB = P*Ba.
    Vec3 tmp = {0.0, 0.0, 0.0};
    matVec3(p_, Ba, tmp);
    for (int i = 0; i < 3; ++i) pb_[i] = tmp[i];

    // Modelo de referencia discreto ZOH, recalculado a partir de Am y Ea.
    if (!discretizeZoh3(am_, Ea, LQIMRAC_TS, ad_, bd_)) {
        Serial.println("[LQI-MRAC] ERROR: fallo la discretizacion ZOH.");
        configured_ = false;
        return false;
    }

    configured_ = true;

    Serial.println("[LQI-MRAC] Configuracion calculada en ESP32:");
    Serial.printf("  Qdiag = [%.3f, %.3f, %.3f], R = %.6f\r\n",
                  Q_LQI[0][0], Q_LQI[1][1], Q_LQI[2][2], R_LQI);
    Serial.printf("  K_LQI = [%.8f, %.8f, %.8f]\r\n",
                  kBase_[0], kBase_[1], kBase_[2]);
    Serial.printf("  Gamma = [%.3f, %.3f, %.3f], Ts = %.3f ms\r\n",
                  GAMMA_LQI[0], GAMMA_LQI[1], GAMMA_LQI[2], LQIMRAC_TS * 1000.0);
    Serial.printf("  PB = [%.8f, %.8f, %.8f]^T\r\n",
                  pb_[0], pb_[1], pb_[2]);

    return true;
}

void LQIMRAC::Reset() {
    if (!configured_ && !Configure()) {
        initialized_ = false;
        stopMotor();
        return;
    }

    const double theta = static_cast<double>(readAngle());
    double omega = 0.0;
    if (!readGyroRadPerSec(omega) || !isfinite(omega)) omega = 0.0;

    xi_ = 0.0;
    // Reinicio del filtro PWM
    uFiltered_ = 0.0;
    filterInitialized_ = false;
    const double x1 = isfinite(theta) ? (theta - THETA0) : 0.0;
    const double x2 = omega;

    // Arranque sin error inicial artificial entre modelo y planta.
    xm_[0] = x1;
    xm_[1] = x2;
    xm_[2] = xi_;

    for (int i = 0; i < 3; ++i) k_[i] = kBase_[i];

    const double refRad = trajectory_update(0.0, theta * RAD2DEG);
    lastIntegralError_ = (refRad - THETA0) - x1;

    lastSampleUs_ = micros();
    initialized_ = isfinite(theta);
}

void LQIMRAC::Run(bool motorEnabled, bool sigmaEnabled, bool filterEnabled) {
    sigmaEnabled = sigmaEnabled && SIGMA_FEATURE;
    filterEnabled = filterEnabled && FILTER_FEATURE; 
    if (!initialized_) {
        Reset();
        if (!initialized_) {
            stopMotor();
            return;
        }
    }

    const uint32_t nowUs = micros();
    const uint32_t elapsedUs = static_cast<uint32_t>(nowUs - lastSampleUs_);
    if (elapsedUs < LQIMRAC_TS_US) return;

    if (elapsedUs > 2UL * LQIMRAC_TS_US) lastSampleUs_ = nowUs;
    else lastSampleUs_ += LQIMRAC_TS_US;

    const double theta = static_cast<double>(readAngle());
    double omega = 0.0;
    if (!readGyroRadPerSec(omega) || !isfinite(omega) || !isfinite(theta)) {
        stopMotor();
        return;
    }

    const double refRad = trajectory_update(LQIMRAC_TS, theta * RAD2DEG);
    const double x1 = theta - THETA0;
    const double x2 = omega;
    const double rho = refRad - THETA0;
    const double integralError = rho - x1;

    // Estado aumentado real xa = [theta-theta0, omega, integral(error)]^T.
    const double xa[3] = {x1, x2, xi_};

    // u = u0 - Ka' * xa. u0 se expresa en porcentaje PWM.
    const double u0 =
        (ARM_M * GRAVITY * ARM_LC * sin(THETA0)) / (ARM_R * KUF);
    const double uRaw = u0 - k_[0] * xa[0] - k_[1] * xa[1] - k_[2] * xa[2];
    if (!isfinite(uRaw)) {
        stopMotor();
        return;
    }

    
    const double uSat = constrain(
        uRaw, PWM_MIN, PWM_MAX
    );

    const bool saturated =
        (uRaw > PWM_MAX) || (uRaw < PWM_MIN);

    // PWM que finalmente se envia al motor
    double uApplied = uSat;

    if (filterEnabled && motorEnabled) {

        // Coeficiente discreto del filtro pasa bajos
        const double alpha = 1.0 - exp(
            -2.0 * 3.14159265358979323846
            * PWM_FILTER_FC * LQIMRAC_TS
        );

        // Inicializacion desde el primer PWM calculado
        if (!filterInitialized_) {

            uFiltered_ = uSat;
            filterInitialized_ = true;

        } else {

            uFiltered_ += alpha * (uSat - uFiltered_);
        }

        uApplied = constrain(
            uFiltered_, PWM_MIN, PWM_MAX
        );

    } else {

        uFiltered_ = motorEnabled ? uSat : 0.0;
        filterInitialized_ = false;
    }

    // Aplicar PWM al motor
    if (motorEnabled) {

        setMotorPWM(percentToPWM(uApplied));

    } else {

        stopMotor();
    }


    const SystemCommandState st = serial_reader_get_state();
    const bool adaptationEnabled = motorEnabled && st.mracAdaptationEnabled;
    const double gammaScale = st.mracGammaScale;

    // Integrador LQI con anti-windup condicional.
    // du/dt debido al integrador = -Ki * integralError.
    const double dUFromIntegral = -k_[2] * integralError;
    const bool integralWouldUnwind =
        (uRaw > PWM_MAX && dUFromIntegral < 0.0) ||
        (uRaw < PWM_MIN && dUFromIntegral > 0.0);

    if (motorEnabled &&
        (!st.antiWindupEnabled || !saturated || integralWouldUnwind)) {
        xi_ += 0.5 * LQIMRAC_TS * (lastIntegralError_ + integralError);
    }
    lastIntegralError_ = integralError;

    // Error MRAC y ley adaptativa: dK = -Gamma * xa * (e' * P * Ba).
    // La adaptacion se congela en modo seco y durante saturacion con anti-windup.
    const double e[3] = {xm_[0] - xa[0], xm_[1] - xa[1], xm_[2] - xa[2]};
    const double sigma = e[0] * pb_[0] + e[1] * pb_[1] + e[2] * pb_[2];

    
    // Adaptacion MRAC con modificacion sigma opcional
    if (adaptationEnabled &&
        (!st.antiWindupEnabled || !saturated)) {

        for (int i = 0; i < 3; ++i) {

            // Ley de adaptacion MRAC original
            double dKi =
                -gammaScale * GAMMA_LQI[i]
                * xa[i] * sigma;

            // Modificacion sigma centrada
            // en las ganancias nominales del LQI
            if (sigmaEnabled) {

                const double deltaK =
                    k_[i] - kBase_[i];

                dKi -= SIGMA_LQI[i] * deltaK;
            }

            // Integracion de Euler
            k_[i] += LQIMRAC_TS * dKi;
        }

        // Conservar los limites de seguridad existentes
        k_[0] = constrain(k_[0], K1_MIN, K1_MAX);
        k_[1] = constrain(k_[1], K2_MIN, K2_MAX);
        k_[2] = constrain(k_[2], KI_MIN, KI_MAX);
    }


    // Modelo de referencia discreto recalculado en Configure():
    // xm[k+1] = Ad*xm[k] + Bd*rho[k].
    double xmNext[3] = {0.0, 0.0, 0.0};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) xmNext[i] += ad_[i][j] * xm_[j];
        xmNext[i] += bd_[i] * rho;
    }
    for (int i = 0; i < 3; ++i) xm_[i] = xmNext[i];

    if (st.teleplotEnabled) {
        const double errorRad = refRad - theta;
        sendTeleplotTelemetry(
            refRad,
            theta,
            errorRad,
            motorEnabled ? uApplied : 0.0,
            uRaw
        );

        static uint32_t lastTelemetryMs = 0;
        const uint32_t nowMs = millis();
        if (static_cast<uint32_t>(nowMs - lastTelemetryMs) >= TELEPLOT_INTERVAL_MS) {
            lastTelemetryMs = nowMs;
            Serial.printf(
                ">LQIMRAC_ThetaM[deg]:%.2f\r\n"
                ">LQIMRAC_xi:%.6f\r\n"
                ">LQIMRAC_k1:%.6f\r\n"
                ">LQIMRAC_k2:%.6f\r\n"
                ">LQIMRAC_ki:%.6f\r\n"
                ">LQIMRAC_e1:%.6f\r\n"
                ">LQIMRAC_e2:%.6f\r\n"
                ">LQIMRAC_e3:%.6f\r\n"
                ">LQIMRAC_sigma:%.8f\r\n"
                ">LQIMRAC_adapt:%.0f\r\n",
                xm_[0] * RAD2DEG + 50.0,
                xi_, k_[0], k_[1], k_[2],
                e[0], e[1], e[2], sigma,
                adaptationEnabled ? 1.0 : 0.0);
            // Comparacion de las señales de control
            Serial.printf(
                ">LQI_PWM_Sat:%.4f\r\n", uSat
            );

            Serial.printf(
                ">LQI_PWM_Filtered:%.4f\r\n",
                motorEnabled ? uApplied : 0.0
            );

            // Estado de las mejoras
            Serial.printf(
                ">LQI_SigmaEnabled:%d\r\n",
                sigmaEnabled ? 1 : 0
            );

            Serial.printf(
                ">LQI_FilterEnabled:%d\r\n",
                filterEnabled ? 1 : 0
            );
        }
    }
}
