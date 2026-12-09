%% Parametros del modelo linealizado (ThetaLin = 50 deg)
clear; clc; close all;

r = 135.0e-3;              % radio al motor [m]
lc = 40.67e-3;             % distancia al centro de masa [m]
I = 3.2 * 382.232e-7;      % inercia brazo [kg*m^2]
m = 30.00e-3;              % masa brazo [kg]
g = 9.81;                  % gravedad [m/s^2]
ThetaLin = deg2rad(50);

B = 6 * 0.0041;            % friccion viscosa efectiva [N*s/m]
Tc = 2.7425e-05;           % torque minimo de friccion [N*m]
kuf = 9.2568e-04;          % ganancia lineal PWM -> empuje [N/%PWM]
Kuf = kuf;                 % alias para HINFINITO_SIMULINK.slx
tau_act = 0.06;            % polo dominante actuador [s]
Ts = 0.005;                % periodo de muestreo ESP32 [s]

%% Planta de 2 salidas (AS5600 + BMI160) con polo de actuador
Ap = [0, 1, 0;
    -lc * g * m * cos(ThetaLin) / I, -B * r^2 / I, r * Kuf / I;
    0, 0, -1 / tau_act];
Bp = [0; 0; 1 / tau_act];
Cp = [1, 0, 0; 0, 1, 0];
Dp = [0; 0];

Gp = ss(Ap, Bp, Cp, Dp);
s = tf('s');

%% Pesos y sintesis H-infinito con augw
M1 = 1.45;
wb1 = 7.0;
A1 = 1e-4;
W1T = tf([1 / M1, wb1], [1, wb1 * A1]);
W1 = [W1T, 0; 0, 0];

W2 = 0.0050 * tf([1 / 5.0, 1], [1 / 400, 1]) * tf([1 / 12.0, 1], [1 / 400, 1]);

W3T = tf([1 / 2.0, 35], [1 / 500, 150]);
W3 = [W3T, 0; 0, tf(1e-5)];

augmented = augw(Gp, W1, W2, W3);
ncont = 1;
nmeas = 2;
[K_full, sys_CL, gam, info] = hinfsyn(augmented, nmeas, ncont);
gam

%% Eliminacion de polos ultrarrapidos (> 1000 rad/s) y orden modal (x(1) = integrador)
Km = modalreal(K_full);
K_mod = modred(Km, abs(eig(Km.A)) > 1000, 'MatchDC');

nMod = order(K_mod);
is1x1 = arrayfun(@(k) norm(K_mod.A(k, [1:k-1, k+1:nMod])) < 1e-10 && ...
    norm(K_mod.A([1:k-1, k+1:nMod], k)) < 1e-10, 1:nMod);
diagAbs = abs(diag(K_mod.A));
diagAbs(~is1x1) = inf;
[~, idxSlow] = min(diagAbs);
perm = [idxSlow, setdiff(1:nMod, idxSlow, 'stable')];
K1 = ss(K_mod.A(perm, perm), K_mod.B(perm, :), K_mod.C(:, perm), K_mod.D);
K = tf(K1);

%% Verificacion en frecuencia y tiempo
Sth = minreal(sys_CL(1, 1) / W1T);   % referencia theta -> error theta
KSr = minreal(sys_CL(3, 1) / W2);    % referencia theta -> control
Tth = minreal(sys_CL(4, 1) / W3T);   % referencia theta -> theta
L   = minreal(K1 * Gp);

figure(1)
subplot(2, 2, 1), sigma(Sth, 1 / W1T), grid on, title('S_\theta vs 1/W_1')
subplot(2, 2, 2), sigma(KSr, 1 / W2),  grid on, title('KS vs 1/W_2')
subplot(2, 2, 3), sigma(Tth, 1 / W3T), grid on, title('T_\theta vs 1/W_3')
subplot(2, 2, 4), step(Tth),           grid on, title('Escalón \theta')

figure(2)
margin(L)
grid on

%% Discretizacion (para exportar a ESP32: exportar_Hinf_ESP32(K1, Ts, 'tustin'))
K_min = minreal(K)
K_discrete = c2d(K1, Ts, 'tustin')
[Ad, Bd, Cd, Dd] = ssdata(K_discrete);
