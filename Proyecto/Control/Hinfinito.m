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
Gp.u = 'u_p';
Gp.y = {'y_th', 'y_om'};

s = tf('s');

%% Pesos y sintesis H-infinito
M1 = 1.45;
wb1 = 7.0;
A1 = 1e-4;
W1 = tf([1 / M1, wb1], [1, wb1 * A1]);

kdu = 55;
Wdu = kdu * tf([1, 0], [1, wb1]);

W2 = 0.0050 * tf([1 / 5.0, 1], [1 / 400, 1]) * tf([1 / 12.0, 1], [1 / 400, 1]);
W3 = tf([1 / 2.0, 35], [1 / 500, 150]);

Wnth = tf([0.0035 / 50, 1e-6], [1 / 500, 1]);
Wnom = 0.018 * tf([1 / 20, 0.2], [1 / 500, 1]);

W1_ss   = ss(W1);   W1_ss.u   = 'e_th_true'; W1_ss.y   = 'z1';
W2_ss   = ss(W2);   W2_ss.u   = 'u';         W2_ss.y   = 'z2';
W3_ss   = ss(W3);   W3_ss.u   = 'y_th';      W3_ss.y   = 'z3';
Wdu_ss  = ss(Wdu);  Wdu_ss.u  = 'du';        Wdu_ss.y  = 'd_in';
Wnth_ss = ss(Wnth); Wnth_ss.u = 'n_th';      Wnth_ss.y = 'dn_th';
Wnom_ss = ss(Wnom); Wnom_ss.u = 'n_om';      Wnom_ss.y = 'dn_om';

P = connect(Gp, W1_ss, W2_ss, W3_ss, Wdu_ss, Wnth_ss, Wnom_ss, ...
    sumblk('u_p = u + d_in'), sumblk('e_th_true = r - y_th'), ...
    sumblk('e_th = e_th_true - dn_th'), sumblk('e_om = -y_om - dn_om'), ...
    {'r', 'du', 'n_th', 'n_om', 'u'}, {'z1', 'z2', 'z3', 'e_th', 'e_om'});

[K_full, sys_CL, gam] = hinfsyn(P, 2, 1);
gam

%% Reduccion modal a orden 4 (x(1) = integrador) y verificacion
Km = modalreal(K_full);
K_no_fast = modred(Km, abs(eig(Km.A)) > 250, 'MatchDC');
K_red = balred(K_no_fast, min(4, order(K_no_fast)), balredOptions('StateElimMethod', 'MatchDC'));
K_mod = canon(K_red, 'modal');

nMod = order(K_mod);
is1x1 = arrayfun(@(k) norm(K_mod.A(k, [1:k-1, k+1:nMod])) < 1e-10 && ...
    norm(K_mod.A([1:k-1, k+1:nMod], k)) < 1e-10, 1:nMod);
diagAbs = abs(diag(K_mod.A));
diagAbs(~is1x1) = inf;
[~, idxSlow] = min(diagAbs);
perm = [idxSlow, setdiff(1:nMod, idxSlow, 'stable')];
K1 = ss(K_mod.A(perm, perm), K_mod.B(perm, :), K_mod.C(:, perm), K_mod.D);
K = tf(K1);

L   = minreal(K1 * Gp);
Tth = minreal(Gp(1) * K1(1, 1) / (1 + L));
Sth = minreal(1 - Tth);
KSr = minreal(K1(1, 1) / (1 + L));

figure(1)
subplot(2, 2, 1), sigma(Sth, 1 / W1), grid on, title('S_\theta vs 1/W_1')
subplot(2, 2, 2), sigma(KSr, 1 / W2), grid on, title('KS vs 1/W_2')
subplot(2, 2, 3), sigma(Tth, 1 / W3), grid on, title('T_\theta vs 1/W_3')
subplot(2, 2, 4), step(Tth),          grid on, title('Escalón \theta')

figure(2)
margin(L)
grid on

%% Discretizacion (para exportar a ESP32: exportar_Hinf_ESP32(K1, Ts, 'tustin', 0.0, 0.0))
K_min = minreal(K)
K_discrete = c2d(K1, Ts, 'tustin')
[Ad, Bd, Cd, Dd] = ssdata(K_discrete);
