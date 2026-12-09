%% Punto 4 - Robustez frente a Incertidumbre Paramétrica (80%, 90%, 110%, 120%)
clear; clc; close all;

%% 1. Parámetros nominales conocidos por el controlador
k = 0.149; J = 42.51; b = 0.01; R = 6; l = 0.05; g = 9.8;
m_real = 300;   % Masa real desconocida [kg]
m_hat0 = 50;    % Estimación inicial [kg]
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

%% 3. Diseño nominal del controlador adaptativo (PD + Lyapunov)
kp = 100; kd = 20;
A = [0, 1; -kp, -kd];
B = [0; 1];
P = lyap(A', eye(2));
Gamma_inv = 5e8;

mdl = 'Modelo_Punto4_Robustez_2023';
if ~exist([mdl '.slx'], 'file'), mdl = [mdl '_2023']; end

%% 4. Barrido de escenarios (80%, 90%, 110%, 120%)
factores  = [0.80, 0.90, 1.10, 1.20];
colores   = {'b-', 'g-', 'r--', 'm-'};
t_sim_end = 25;

figure('Name', 'Punto 4 - Robustez frente a Incertidumbre Paramétrica', 'Color', 'w');

fprintf('%-9s | %-11s | %-12s | %-12s | %-10s | %-10s | %-11s\n', ...
    'Escenario', 'ts_pos(2%)', 'max|e_theta|', 'max|e_thp|', 'm_hat(tf)', 'm_eq=a^2*m', 'ts_mhat(2%)');
fprintf('%s\n', repmat('-', 1, 90));

for idx = 1:length(factores)
    alpha = factores(idx);

    % Parámetros reales perturbados de la planta
    k_real = alpha * k;  J_real = alpha * J;
    g_real = alpha * g;  l_real = alpha * l;  R_real = alpha * R;
    A_planta_real = [0, 1; 0, -(b*R_real + k_real^2)/(J_real*R_real)];
    B_planta_real = [0, 0; k_real/(J_real*R_real), -1/J_real];
    m_eq_teorico  = alpha^2 * m_real;

    out   = sim(mdl, 'StopTime', num2str(t_sim_end));
    t     = out.get('theta').Time;
    th    = out.get('theta').Data;
    e1    = out.get('e_theta').Data;
    e2    = out.get('e_thetap').Data;
    m_est = out.get('m_hat').Data;

    % Tiempos de establecimiento (2%)
    i_pos = find(abs(th - thf) > 0.02 * thf, 1, 'last');
    ts_pos = 0; if ~isempty(i_pos), ts_pos = t(min(i_pos + 1, length(t))); end

    i_m = find(abs(m_est - m_eq_teorico) > 0.02 * abs(m_eq_teorico - m_hat0), 1, 'last');
    ts_mhat = 0; if ~isempty(i_m), ts_mhat = t(min(i_m + 1, length(t))); end

    fprintf('  %3.0f%%    | %7.4f s   | %.4e   | %.4e   | %6.2f kg  | %6.2f kg  | %7.3f s\n', ...
        alpha*100, ts_pos, max(abs(e1)), max(abs(e2)), m_est(end), m_eq_teorico, ts_mhat);

    lbl = sprintf('%.0f%%', alpha*100);

    subplot(2,2,1);
    if idx == 1
        th_d = interp1(out.get('theta_des').Time, out.get('theta_des').Data, t, 'linear', 'extrap');
        plot(t, th_d, 'k:', 'LineWidth', 1.8, 'DisplayName', '\theta_d'); hold on;
    end
    plot(t, th, colores{idx}, 'LineWidth', 1.3, 'DisplayName', lbl); hold on;

    subplot(2,2,2); plot(t, e1, colores{idx}, 'LineWidth', 1.3, 'DisplayName', lbl); hold on;
    subplot(2,2,3); plot(t, e2, colores{idx}, 'LineWidth', 1.3, 'DisplayName', lbl); hold on;
    subplot(2,2,4); plot(t, m_est, colores{idx}, 'LineWidth', 1.4, 'DisplayName', sprintf('%s (m_{eq}=%.0f)', lbl, m_eq_teorico)); hold on;
end

subplot(2,2,1); grid on; xlim([0, 1.5]); ylabel('\theta [rad]'); title('Posición angular'); legend('Location', 'southeast');
subplot(2,2,2); grid on; xlim([0, 5]);   ylabel('e_\theta [rad]'); title('Error de posición'); legend('Location', 'southeast');
subplot(2,2,3); grid on; xlim([0, 5]);   xlabel('Tiempo [s]'); ylabel('e_{\theta''} [rad/s]'); title('Error de velocidad'); legend('Location', 'northeast');
subplot(2,2,4); yline(m_real, 'k--', 'LineWidth', 1.5, 'DisplayName', 'm_{real}=300');
grid on; xlim([0, t_sim_end]); ylim([0, 480]); xlabel('Tiempo [s]'); ylabel('Masa [kg]');
title('Estimación de masa m_{est}(t)'); legend('Location', 'best');
