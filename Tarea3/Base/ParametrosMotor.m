
% Parámetros nominales de la planta y ganancias iniciales (Punto 1 y 2)

k = 0.149;
J = 42.51;
b = 0.01;
R = 6;
l = 0.05;
g = 9.8;

% Masa nominal (usada por el controlador) y masa real (usada por la planta)
m_nom  = 50;
m_real = 50;
m      = m_nom;

A_planta = [0, 1;
            0, -(b*R + k^2)/(J*R)];
B_planta = [0,       0;
            k/(J*R), -1/J];
C_planta = eye(2);

A = A_planta;
B = B_planta;
C = C_planta;
D = zeros(2,2);
Sys = ss(A, B, C, D);

% Condición inicial de la planta [theta(0); thetap(0)] y ganancias PD
x0_planta = [0; 0];
kd = 20;
kp = 100;
