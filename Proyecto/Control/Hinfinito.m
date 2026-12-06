%% Parametros del modelo linealizado (ThetaLin = 50 deg)
clear; clc; close all;

r = 135.0e-3;            % radio al motor [m]
lc = 40.67e-3;           % distancia al centro de masa [m]
I = 3.2 * 382.232e-7;    % inercia brazo [kg*m^2]
m = 30.00e-3;            % masa brazo [kg]
g = 9.81;                % gravedad [m/s^2]
ThetaLin = deg2rad(50);

B = 6 * 0.0041;          % friccion viscosa ajustada [N*s/m]
kuf = 9.2568e-04;        % ganancia lineal PWM -> empuje [N/%PWM]
Ts = 0.005;              % periodo de muestreo ESP32 [s]

%% Planta de 2 salidas (AS5600 + filtro OSR4 del BMI160 a 200 Hz)
w_bmi = 2 * pi * 18.4;
A_p = [0, 1, 0;
       -lc * g * m * cos(ThetaLin) / I, -B * r^2 / I, 0;
       0, w_bmi, -w_bmi];
B_p = [0; r * kuf / I; 0];
C_p = [1, 0, 0; 0, 0, 1];
D_p = [0; 0];

Gdob = ss(A_p, B_p, C_p, D_p);
Gdob.u = 'u_in';
Gdob.y = {'th', 'om'};

s = tf('s');

%% Pesos y sintesis H-infinito
M1T = 1.50;
A1T = 1e-4;
Wb1T = 1.8;
W1T = tf([1 / M1T, Wb1T], [1, A1T * Wb1T]);

u_max = 400;
W2 = (1 / u_max) * tf([1 / 60, 1], [1 / 500, 1]);

M3T = 0.04;
A3T = 1.35;
Wb3T = 185;
W3T = tf([1 / M3T, Wb3T], [1, A3T * Wb3T]);

Wp    = 135 * tf([1, 0], [1, Wb1T]);
Wn_th = 0.025 * tf([1, 0], [1, 10]);
Wn_om = tf([6.5, 0.04 * 40], [1, 40]);

Wp_s = ss(Wp);     Wp_s.u = 'p';    Wp_s.y = 'dp';
Wn1  = ss(Wn_th);  Wn1.u  = 'n1';   Wn1.y  = 'dn1';
Wn2  = ss(Wn_om);  Wn2.u  = 'n2';   Wn2.y  = 'dn2';
W1_s = ss(W1T);    W1_s.u = 'e_th'; W1_s.y = 'z1';
W2_s = ss(W2);     W2_s.u = 'u';    W2_s.y = 'z2';
W3_s = ss(W3T);    W3_s.u = 'th';   W3_s.y = 'z3';

P = connect(Gdob, Wp_s, Wn1, Wn2, W1_s, W2_s, W3_s, ...
    sumblk('u_in = u + dp'), sumblk('e_th = r - th'), ...
    sumblk('v1 = r - th - dn1'), sumblk('v2 = -om - dn2'), ...
    {'p', 'n1', 'n2', 'r', 'u'}, {'z1', 'z2', 'z3', 'v1', 'v2'});

ncont = 1;
nmeas = 2;
[K_full, sys_CL, gam1, info] = hinfsyn(P, nmeas, ncont);
gam1

%% Reduccion a orden 4 y verificacion en frecuencia y tiempo
K1 = balred(K_full, 4, balredOptions('StateElimMethod', 'Truncate'));
K = tf(K1);

L   = minreal(K1 * Gdob);
Tth = minreal(Gdob(1) * K1(1, 1) / (1 + L));
Sth = minreal(1 - Tth);
KSr = minreal(K1(1, 1) / (1 + L));

figure(1)
subplot(2, 2, 1), sigma(Sth, 1 / W1T), grid on, title('S_\theta vs 1/W_1')
subplot(2, 2, 2), sigma(KSr, 1 / W2),  grid on, title('KS vs 1/W_2')
subplot(2, 2, 3), sigma(Tth, 1 / W3T), grid on, title('T_\theta vs 1/W_3')
subplot(2, 2, 4), step(Tth),           grid on, title('Escalón \theta')

figure(2)
margin(L)
grid on

%% Discretizacion (para exportar a ESP32: exportar_Hinf_ESP32(K1, Ts, 'zoh', 0.0, 0.0))
K_min = minreal(K)
K_discrete = c2d(K1, Ts, 'zoh')
