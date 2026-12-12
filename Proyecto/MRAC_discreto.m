%% =================================================
%     DISCRETIZACION DEL MRAC DIRECTO BASADO EN LQR
% ==================================================
% Ejecutar DESPUES de Proyecto/MRAC.m (usa Am, Bm, Bss, Plyap, Klqr0,
% Kfiltro0, GammaX, GammaFiltro, ThetaLin, u0 y xm0 del workspace).
%
% Esquema de discretizacion:
%   - Modelo de referencia: ZOH exacto (c2d), con una segunda entrada para
%     el deficit de saturacion (anti-windup por modificacion del modelo).
%   - Ley de adaptacion (integradores de K): Euler hacia adelante.
%   - Proyeccion: saturacion de las ganancias en [Kmin, Kmax].
%
% Resultado de la verificacion por simulacion (planta no lineal, escalon
% de 50 a 90 grados): Ts = 2 ms reproduce el MRAC continuo; con Ts = 5 ms
% la adaptacion de Kfiltro (GammaFiltro = 1e5) queda cerca del limite de
% estabilidad de Euler y oscila si hay un periodo de retardo.

%% 1. Periodo de muestreo
Ts = 0.002;   % [s]  (500 Hz)

%% 2. Modelo de referencia discreto (ZOH)
%   xm[k+1] = Ad*xm[k] + Bd*rho[k] + Bdu*(uSat[k] - uRaw[k])
sysRefC = ss(Am, [Bm, Bss], eye(2), zeros(2,2));
sysRefD = c2d(sysRefC, Ts, 'zoh');

Ad  = sysRefD.A;
Bd  = sysRefD.B(:,1);   % entrada: rho = ref - ThetaLin
Bdu = sysRefD.B(:,2);   % entrada: deficit de saturacion (anti-windup)

disp('Polos del modelo de referencia discreto:'); disp(eig(Ad));
disp('Polos esperados exp(eig(Am)*Ts):');         disp(exp(eig(Am)*Ts));

%% 3. Termino de adaptacion  sigma = e'*Plyap*Bss = e'*PB
PB = Plyap*Bss;

%% 4. Limites de proyeccion (mismos que el firmware)
Kmin = [-50;   0;   0];   % [k1; k2; kf]
Kmax = [200;  80; 250];

%% 5. Ganancias iniciales para el bloque discreto
K0d = [Klqr0; Kfiltro0];

%% 6. Constantes listas para copiar en MRAC.cpp
fprintf('\n// ---- Constantes MRAC discreto, Ts = %g s ----\n', Ts);
fprintf('constexpr uint32_t MRAC_TS_US = %dUL;\n', round(Ts*1e6));
fprintf('constexpr double MRAC_TS_S = %.6g;\n', Ts);
fprintf('constexpr double AD11 = %.12g;\n', Ad(1,1));
fprintf('constexpr double AD12 = %.12g;\n', Ad(1,2));
fprintf('constexpr double AD21 = %.12g;\n', Ad(2,1));
fprintf('constexpr double AD22 = %.12g;\n', Ad(2,2));
fprintf('constexpr double BD1  = %.12g;\n', Bd(1));
fprintf('constexpr double BD2  = %.12g;\n', Bd(2));
fprintf('constexpr double BDU1 = %.12g;\n', Bdu(1));
fprintf('constexpr double BDU2 = %.12g;\n', Bdu(2));
fprintf('constexpr double PB1  = %.12g;\n', PB(1));
fprintf('constexpr double PB2  = %.12g;\n', PB(2));
fprintf('constexpr double K1_INIT = %.12g;\n', K0d(1));
fprintf('constexpr double K2_INIT = %.12g;\n', K0d(2));
fprintf('constexpr double KF_INIT = %.12g;\n', K0d(3));