%% Prueba H-infinito SIN reduccion modal ni ordenamiento (quitando L43-L66 de Hinfinito.m)
clear; clc; close all;

%% 1. Parametros fisicos de la planta y actuador
r        = 135.0e-3;          % radio al motor [m]
lc       = 40.67e-3;          % distancia al centro de masa [m]
I        = 3.2 * 382.232e-7;  % inercia brazo [kg*m^2]
m        = 30.00e-3;          % masa brazo [kg]
g        = 9.81;              % gravedad [m/s^2]
ThetaLin = deg2rad(125);      % punto de linealizacion robusto (estable 10..160 deg)

B        = 6 * 0.0041;        % friccion viscosa efectiva [N*s/m]
Tc       = 2.7425e-05;        % torque minimo de friccion [N*m]
kuf      = 9.2568e-04;        % ganancia lineal PWM -> empuje [N/%PWM]
Kuf      = kuf;               % alias para Simulink
tau_act  = 0.06;              % polo dominante ESC + motor + helice [s]
Ts       = 0.005;             % periodo de muestreo ESP32 [s] (200 Hz)

%% 2. Planta linealizada de orden 3 + retardo digital efectivo (1.5*Ts)
s = tf('s');

makeGa = @(ang) (kuf * (r / I)) / ...
    ((tau_act * s + 1) * (s^2 + (B * r^2 / I) * s + (lc * g * m * cosd(ang) / I)));

[numD, denD] = pade(1.5 * Ts, 1);
Gp = ss(makeGa(rad2deg(ThetaLin)) * tf(numD, denD));

%% 3. Filtros de ponderacion W1, W2, W3 y sintesis directa con mixsyn
M1 = 1.5; wb1 = 6.0; A1 = 1e-4;
W1 = tf([1 / M1, wb1], [1, wb1 * A1]);
W2 = 0.0005 * tf([1 / 150, 1], [1 / 500, 1]);
W3 = tf([1 / 150, 0.05], [1 / 500, 1]);

[K_full, sys_CL, gam] = mixsyn(Gp, W1, W2, W3);
fprintf('H-infinito SIN reduccion (ThetaLin = %.0f deg) | gamma = %.4f | orden = %d\n', ...
    rad2deg(ThetaLin), gam, order(K_full));

%% 4. Sin reduccion modal ni reordenamiento de x[0]: uso directo de K_full
K1 = K_full;
K  = tf(K1);

%% 5. Discretizacion (sin sobrescribir Hinf_coefs.h) y graficas
K_discrete = exportar_Hinf_ESP32(K1, Ts, 'tustin', '');
[Ad, Bd, Cd, Dd] = ssdata(K_discrete);

Sth = minreal(sys_CL(1, 1) / W1);
KSr = minreal(sys_CL(2, 1) / W2);
Tth = minreal(sys_CL(3, 1) / W3);
L   = minreal(K1 * Gp);

figure(1)
subplot(2, 2, 1), sigma(Sth, 1 / W1), grid on, title('S_\theta vs 1/W_1')
subplot(2, 2, 2), sigma(KSr, 1 / W2), grid on, title('KS vs 1/W_2')
subplot(2, 2, 3), sigma(Tth, 1 / W3), grid on, title('T_\theta vs 1/W_3')
subplot(2, 2, 4), step(Tth),          grid on, title('Escalón \theta')

figure(2)
margin(L), grid on
