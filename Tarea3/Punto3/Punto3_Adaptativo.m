%% Punto 3 - Control Adaptativo Directo por Dinámica Inversa y Lyapunov
clear; clc; close all;

%% 1. Parámetros nominales y masa real desconocida
k = 0.149; J = 42.51; b = 0.01; R = 6; l = 0.05; g = 9.8;
m_real = 300;   % Masa real desconocida [kg]
m_hat0 = 50;    % Estimación inicial [kg]

A_planta = [0, 1; 0, -(b*R + k^2)/(J*R)];
B_planta = [0, 0; k/(J*R), -1/J];
C_planta = eye(2);

%% 2. Trayectoria polinómica de 5to orden (0 -> pi/6 en [0, 0.5] s)
tf = 0.5; thf = pi/6;
A_traj = [0, 0, 0, 0, 0, 1;
          tf^5, tf^4, tf^3, tf^2, tf, 1;
          0, 0, 0, 0, 1, 0;
          5*tf^4, 4*tf^3, 3*tf^2, 2*tf, 1, 0;
          0, 0, 0, 2, 0, 0;
          20*tf^3, 12*tf^2, 6*tf, 2, 0, 0];
p   = linsolve(A_traj, [0; thf; 0; 0; 0; 0]);
dp  = polyder(p);
ddp = polyder(dp);

%% 3. Control PD, Lyapunov (A'*P + P*A = -Q) y ganancia adaptativa
kp = 100; kd = 20;
A = [0, 1; -kp, -kd];
B = [0; 1];
Q = eye(2);
P = lyap(A', Q);
Gamma_inv = 5e8;

fprintf('Matriz P (autovalores: [%.5f, %.5f]):\n', eig(P));
disp(P);

%% 4. Simulación en Simulink
mdl = 'Modelo_Punto3_Adaptativo_2023';
if ~exist([mdl '.slx'], 'file'), mdl = [mdl '_2023']; end
out = sim(mdl, 'StopTime', '20');

t      = out.get('theta').Time;
th     = out.get('theta').Data;
th_des = interp1(out.get('theta_des').Time, out.get('theta_des').Data, t, 'linear', 'extrap');
thp    = out.get('thetap').Data;
thp_d  = interp1(out.get('thetap_des').Time, out.get('thetap_des').Data, t, 'linear', 'extrap');
e1     = out.get('e_theta').Data;
e2     = out.get('e_thetap').Data;
m_est  = out.get('m_hat').Data;

fprintf('t_f = %.1f s -> theta = %.6f rad (des=%.6f), e_th = %.3e rad, m_hat = %.4f kg\n', ...
    t(end), th(end), thf, e1(end), m_est(end));

%% 5. Gráfica única (2x2) con las señales del Punto 3.5
figure('Name', 'Punto 3 - Control Adaptativo', 'Color', 'w');

subplot(2,2,1);
plot(t, th_des, 'k--', 'LineWidth', 1.6); hold on;
plot(t, th, 'b-', 'LineWidth', 1.4);
grid on; xlim([0, 1.5]);
ylabel('\theta(t) [rad]'); title('Posición angular');
legend('\theta_d', '\theta', 'Location', 'southeast');

subplot(2,2,2);
plot(t, thp_d, 'k--', 'LineWidth', 1.6); hold on;
plot(t, thp, 'b-', 'LineWidth', 1.4);
grid on; xlim([0, 1.5]);
ylabel('\theta''(t) [rad/s]'); title('Velocidad angular');
legend('\theta''_d', '\theta''', 'Location', 'northeast');

subplot(2,2,3);
yyaxis left;  plot(t, e1, 'r-', 'LineWidth', 1.4); ylabel('e_\theta [rad]');
yyaxis right; plot(t, e2, 'm--', 'LineWidth', 1.2); ylabel('e_{\theta''} [rad/s]');
grid on; xlabel('Tiempo [s]'); title('Errores de seguimiento');
legend('e_\theta', 'e_{\theta''}', 'Location', 'southeast');

subplot(2,2,4);
plot(t, m_est, 'b-', 'LineWidth', 1.6); hold on;
yline(m_real, 'r--', 'LineWidth', 1.5);
grid on; ylim([0, 410]);
xlabel('Tiempo [s]'); ylabel('Masa [kg]'); title('Estimación de masa m_{est}(t)');
legend('m_{est}(t)', 'm_{real} = 300 kg', 'Location', 'southeast');
