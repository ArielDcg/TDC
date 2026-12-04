%% Parametros del modelo linealizado (ThetaLin = 50 deg)
clear; clc; close all;

r = 135.0e-3;          % radio al motor [m]
lc = 40.67e-3;         % distancia al centro de masa [m]
I = 3.2 * 382.232e-7;  % inercia brazo [kg*m^2]
m = 30.00e-3;          % masa brazo [kg]
g = 9.81;              % gravedad [m/s^2]
ThetaLin = deg2rad(50);

B = 6 * 0.0041;        % friccion viscosa ajustada [N*s/m]
kuf = 9.2568e-04;      % ganancia lineal PWM -> empuje [N/%PWM]

%% Planta SISO y planta aumentada de 2 salidas (AS5600 + BMI160)
s = tf('s');
G = kuf * (r / I) / (s^2 + s * (B * r^2) / I + (lc * g * m * cos(ThetaLin)) / I);
Gdob = [G; G * s];     % [theta; omega]

%% Pesos y sintesis H-infinito
M1T = 1.5;
A1T = 0.05;
Wb1T = 15;
W1T = tf([1 / M1T, Wb1T], [1, A1T * Wb1T]);
W1 = [W1T, 0; 0, 0];

W2 = 0.05 * tf(1, 1);

M3T = 0.02;
A3T = 1;
Wb3T = 2 * pi * 100;
W3T = tf([1 / M3T, Wb3T], [1, A3T * Wb3T]);
W3 = [W3T, 0; 0, tf(1e-5)];

augmented = augw(Gdob, W1, W2, W3);
ncont = 1;
nmeas = 2;
[K1, sys_CL, gam1, info] = hinfsyn(augmented, nmeas, ncont);
K = tf(K1);

%% Verificacion en frecuencia y tiempo
Sth = minreal(sys_CL(1, 1) / W1T);   % referencia theta -> error theta
KSr = minreal(sys_CL(3, 1) / W2);    % referencia theta -> control
Tth = minreal(sys_CL(4, 1) / W3T);   % referencia theta -> theta

figure(1)
subplot(2, 2, 1), sigma(Sth, 1 / W1T), grid on, title('S_\theta vs 1/W_1')
subplot(2, 2, 2), sigma(KSr, 1 / W2),  grid on, title('KS vs 1/W_2')
subplot(2, 2, 3), sigma(Tth, 1 / W3T), grid on, title('T_\theta vs 1/W_3')
subplot(2, 2, 4), step(Tth),           grid on, title('Escalón \theta')

L = minreal(K1 * Gdob);   % (1x2)*(2x1) = transferencia escalar de lazo
figure(2)
margin(L)
grid on

%% Reduccion y discretizacion
K_min = minreal(K)
K_discrete = c2d(K_min, 0.005, 'tustin')