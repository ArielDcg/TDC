%% Punto 3 - Control Adaptativo Directo por Dinámica Inversa y Lyapunov
% Basado en la formulación del Prof. Jorge Iván Sofrony:
%   Dinámica del error:  e_dot = A*e + B*phi(t)*Theta_tilde
%   donde e = [theta - theta_d; thetap - thetap_d]
%         Theta = m_real,  Theta_hat = m_hat,  Theta_tilde = m_hat - m_real
%         phi(t) = (g*l/J)*cos(theta)
%   Ecuación de Lyapunov: A'*P + P*A = -Q,  con Q = Q' > 0, P = P' > 0
%   Ley de adaptación:    m_hat_dot = -Gamma^(-1) * phi(t) * B' * P * e

clear; clc; close all;

%% 1. Parámetros físicos nominales de la planta
k = 0.149;      % Constante electromecánica
J = 42.51;      % Inercia equivalente
b = 0.01;       % Fricción viscosa
R = 6;          % Resistencia de armadura [ohm]
l = 0.05;       % Longitud del brazo [m]
g = 9.8;        % Gravedad [m/s^2]

% Masa real desconocida (Punto 3.4) y estimación inicial (valor nominal)
m_real = 300;   % [kg]
m_hat0 = 50;    % [kg]

% Matrices de la planta linealizada en la parte electromecánica (entrada [Va; m*g*l*cos(theta)])
A_planta = [0, 1;
            0, -(b*R + k^2)/(J*R)];
B_planta = [0,      0;
            k/(J*R), -1/J];
C_planta = eye(2);

%% 2. Trayectoria polinómica de 5to orden (0 -> pi/6 en [0, 0.5] s)
t0 = 0;   tf = 0.5;
th0 = 0;  thf = pi/6;

A_traj = [t0^5,     t0^4,    t0^3,   t0^2, t0, 1;
          tf^5,     tf^4,    tf^3,   tf^2, tf, 1;
          5*t0^4,   4*t0^3,  3*t0^2, 2*t0,  1, 0;
          5*tf^4,   4*tf^3,  3*tf^2, 2*tf,  1, 0;
          20*t0^3, 12*t0^2,  6*t0,      2,  0, 0;
          20*tf^3, 12*tf^2,  6*tf,      2,  0, 0];
b_traj = [th0; thf; 0; 0; 0; 0];

p   = linsolve(A_traj, b_traj);
dp  = polyder(p);
ddp = polyder(dp);

%% 3. Ganancias PD, matriz Hurwitz A y solución de Lyapunov A'*P + P*A = -Q
kp = 100;
kd = 20;

A = [0,   1;
    -kp, -kd];
B = [0; 1];

% Matriz de diseño Q = Q' > 0 y solución P = P' > 0
Q = eye(2);
P = lyap(A', Q);

% Verificación de propiedades de Lyapunov
eig_A = eig(A);
eig_P = eig(P);
residuo_lyap = max(abs(A'*P + P*A + Q), [], 'all');

fprintf('=== Verificación de Lyapunov (Punto 3.3) ===\n');
fprintf('Autovalores de A: [%.4f, %.4f]\n', eig_A(1), eig_A(2));
fprintf('Matriz P:\n');
disp(P);
fprintf('Autovalores de P: [%.6f, %.6f] (> 0)\n', eig_P(1), eig_P(2));
fprintf('Residuo ||A''*P + P*A + Q||_inf = %.3e\n\n', residuo_lyap);

% Ganancia de adaptación Gamma^(-1) > 0
Gamma_inv = 5e8;
Gamma     = 1 / Gamma_inv;

%% 4. Simulación en Simulink (m_real = 300 kg, m_hat(0) = 50 kg)
mdl = 'Tarea3_Adaptativo';
if ~exist([mdl '.slx'], 'file') && exist([mdl '_2023.slx'], 'file')
    mdl = [mdl '_2023'];
end

out = sim(mdl, 'StopTime', '20');

% Extracción de señales registradas
ts_th_des  = out.get('theta_des');
ts_th      = out.get('theta');
ts_thp_des = out.get('thetap_des');
ts_thp     = out.get('thetap');
ts_e1      = out.get('e_theta');
ts_e2      = out.get('e_thetap');
ts_mhat    = out.get('m_hat');
ts_Va      = out.get('Va_out');

t      = ts_th.Time;
th     = ts_th.Data;
th_des = interp1(ts_th_des.Time, ts_th_des.Data, t, 'linear', 'extrap');
thp    = ts_thp.Data;
thp_d  = interp1(ts_thp_des.Time, ts_thp_des.Data, t, 'linear', 'extrap');
e1     = ts_e1.Data;
e2     = ts_e2.Data;
m_est  = ts_mhat.Data;
Va     = ts_Va.Data;

fprintf('=== Resultados de Simulación (t_f = %.1f s) ===\n', t(end));
fprintf('Posición final theta(tf)    = %.6f rad (deseada = %.6f rad)\n', th(end), thf);
fprintf('Error final e_theta(tf)     = %.3e rad\n', e1(end));
fprintf('Error final e_thetap(tf)    = %.3e rad/s\n', e2(end));
fprintf('Masa estimada final m_hat   = %.4f kg (real = %.1f kg)\n', m_est(end), m_real);
fprintf('Error paramétrico final     = %.4f kg\n', m_est(end) - m_real);
fprintf('Voltaje máximo |V_in|       = %.2f V\n', max(abs(Va)));

%% 5. Gráficas solicitadas (Punto 3.5)
% Figura 1: Posición y velocidad angular
figure('Name', 'Punto 3 - Seguimiento de Trayectoria', 'Color', 'w');
subplot(2,1,1);
plot(t, th_des, 'k--', 'LineWidth', 1.6); hold on;
plot(t, th, 'b-', 'LineWidth', 1.4);
grid on;
ylabel('\theta(t) [rad]');
title('Seguimiento de posición angular con control adaptativo (m_{real} = 300 kg)');
legend('\theta_d(t) deseada', '\theta(t) real', 'Location', 'best');

subplot(2,1,2);
plot(t, thp_d, 'k--', 'LineWidth', 1.6); hold on;
plot(t, thp, 'b-', 'LineWidth', 1.4);
grid on;
xlabel('Tiempo [s]');
ylabel('\theta''(t) [rad/s]');
title('Seguimiento de velocidad angular');
legend('\theta''_d(t) deseada', '\theta''(t) real', 'Location', 'best');

% Figura 2: Errores de seguimiento
figure('Name', 'Punto 3 - Errores de Seguimiento', 'Color', 'w');
subplot(2,1,1);
plot(t, e1, 'r-', 'LineWidth', 1.4);
grid on;
ylabel('e_\theta(t) [rad]');
title('Error de seguimiento en posición (\theta - \theta_d)');

subplot(2,1,2);
plot(t, e2, 'm-', 'LineWidth', 1.4);
grid on;
xlabel('Tiempo [s]');
ylabel('e_{\theta''}(t) [rad/s]');
title('Error de seguimiento en velocidad (\theta'' - \theta''_d)');

% Figura 3: Estimación en línea de la masa y esfuerzo de control
figure('Name', 'Punto 3 - Estimación de Masa y Voltaje', 'Color', 'w');
subplot(2,1,1);
plot(t, m_est, 'b-', 'LineWidth', 1.6); hold on;
yline(m_real, 'r--', 'LineWidth', 1.5);
grid on;
ylabel('Masa [kg]');
title('Estimación en línea de la masa \hat{m}(t) mediante ley de Lyapunov');
legend('\hat{m}(t) estimada', 'm_{real} = 300 kg', 'Location', 'best');

subplot(2,1,2);
plot(t, Va, 'k-', 'LineWidth', 1.3);
grid on;
xlabel('Tiempo [s]');
ylabel('V_{in}(t) [V]');
title('Señal de control aplicada al motor DC');
