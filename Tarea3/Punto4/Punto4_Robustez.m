%% Punto 4 - Robustez frente a Incertidumbre Paramétrica (80%, 90%, 110%, 120%)
% Evalúa el controlador adaptativo nominal cuando k, J, g, l, R de la planta real
% varían simultáneamente respecto de sus valores nominales en cuatro escenarios.
% Utiliza el modelo Punto4_Robustez.slx (o Punto4_Robustez_2023.slx).

clear; clc; close all;

scriptDir = fileparts(mfilename('fullpath'));
if ~isempty(scriptDir)
    addpath(scriptDir);
    addpath(fullfile(scriptDir, '..', 'Base'));
end

%% 1. Parámetros nominales conocidos por el controlador
k = 0.149;      % Constante electromecánica nominal
J = 42.51;      % Inercia equivalente nominal
b = 0.01;       % Fricción viscosa nominal
R = 6;          % Resistencia de armadura nominal [ohm]
l = 0.05;       % Longitud del brazo nominal [m]
g = 9.8;        % Gravedad nominal [m/s^2]

m_real = 300;   % Masa real desconocida [kg]
m_hat0 = 50;    % Estimación inicial [kg]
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

%% 3. Diseño nominal del controlador adaptativo (PD + Lyapunov)
kp = 100; kd = 20;
A = [0, 1; -kp, -kd];
B = [0; 1];
Q = eye(2);
P = lyap(A', Q);

Gamma_inv = 5e8;
Gamma     = 1 / Gamma_inv;

mdl = 'Modelo_Punto4_Robustez';
if ~exist(fullfile(scriptDir, [mdl '.slx']), 'file') && exist(fullfile(scriptDir, [mdl '_2023.slx']), 'file')
    mdl = [mdl '_2023'];
end

%% 4. Barrido de los cuatro escenarios (80%, 90%, 110%, 120%)
factores   = [0.80, 0.90, 1.10, 1.20];
colores    = {'b-', 'g-', 'r--', 'm-'};
t_sim_end  = 25;

figPosErr = figure('Name', 'Punto 4 - Posición y Errores (4 Escenarios)', 'Color', 'w');
figMasa   = figure('Name', 'Punto 4 - Estimación de Masa (4 Escenarios)', 'Color', 'w');
figVolt   = figure('Name', 'Punto 4 - Voltaje de Control (4 Escenarios)', 'Color', 'w');

fprintf('=== Punto 4: Robustez frente a Incertidumbre Paramétrica (m_real = 300 kg) ===\n');
fprintf('%-10s | %-12s | %-12s | %-12s | %-11s | %-11s | %-12s\n', ...
    'Escenario', 'ts_pos(2%)', 'max|e_theta|', 'max|e_thp|', 'm_hat(tf)', 'm_eq=a^2*m', 'ts_mhat(2%)');
fprintf('%s\n', repmat('-', 1, 93));

for idx = 1:length(factores)
    alpha = factores(idx);

    % Parámetros reales perturbados de la planta
    k_real = alpha * k;
    J_real = alpha * J;
    g_real = alpha * g;
    l_real = alpha * l;
    R_real = alpha * R;

    A_planta_real = [0, 1;
                     0, -(b*R_real + k_real^2)/(J_real*R_real)];
    B_planta_real = [0, 0;
                     k_real/(J_real*R_real), -1/J_real];

    % Valor teórico de compensación estacionaria: m_eq = alpha^2 * m_real
    m_eq_teorico = alpha^2 * m_real;

    % Simulación
    out    = sim(mdl, 'StopTime', num2str(t_sim_end));
    t      = out.get('theta').Time;
    th     = out.get('theta').Data;
    e1     = out.get('e_theta').Data;
    e2     = out.get('e_thetap').Data;
    m_est  = out.get('m_hat').Data;
    Va     = out.get('Va_out').Data;

    % Tiempo de establecimiento en posición (criterio 2% alrededor de thf = pi/6)
    idx_out_pos = find(abs(th - thf) > 0.02 * thf, 1, 'last');
    if isempty(idx_out_pos)
        ts_pos = 0;
    else
        ts_pos = t(min(idx_out_pos + 1, length(t)));
    end

    % Tiempo de establecimiento de la estimación de masa (2% del salto hacia m_eq)
    idx_out_m = find(abs(m_est - m_eq_teorico) > 0.02 * abs(m_eq_teorico - m_hat0), 1, 'last');
    if isempty(idx_out_m)
        ts_mhat = 0;
    else
        ts_mhat = t(min(idx_out_m + 1, length(t)));
    end

    fprintf('  %3.0f%%     | %8.4f s   | %.4e   | %.4e   | %7.2f kg  | %7.2f kg  | %8.3f s\n', ...
        alpha*100, ts_pos, max(abs(e1)), max(abs(e2)), m_est(end), m_eq_teorico, ts_mhat);

    lbl = sprintf('%.0f%% nominal (m_{eq}=%.0f kg)', alpha*100, m_eq_teorico);

    % Gráfica 1: Posición (zoom 0..1.5 s) y Errores (0..5 s)
    figure(figPosErr);
    if idx == 1
        th_des = interp1(out.get('theta_des').Time, out.get('theta_des').Data, t, 'linear', 'extrap');
        subplot(3,1,1);
        plot(t, th_des, 'k:', 'LineWidth', 1.8, 'DisplayName', '\theta_d(t) deseada'); hold on;
    end
    subplot(3,1,1); plot(t, th, colores{idx}, 'LineWidth', 1.3, 'DisplayName', sprintf('%.0f%%', alpha*100)); hold on;
    subplot(3,1,2); plot(t, e1, colores{idx}, 'LineWidth', 1.3, 'DisplayName', sprintf('%.0f%%', alpha*100)); hold on;
    subplot(3,1,3); plot(t, e2, colores{idx}, 'LineWidth', 1.3, 'DisplayName', sprintf('%.0f%%', alpha*100)); hold on;

    % Gráfica 2: Evolución de m_hat(t)
    figure(figMasa);
    plot(t, m_est, colores{idx}, 'LineWidth', 1.5, 'DisplayName', lbl); hold on;
    yline(m_eq_teorico, ':', 'Color', [0.4 0.4 0.4], 'HandleVisibility', 'off');

    % Gráfica 3: Voltaje de control
    figure(figVolt);
    plot(t, Va, colores{idx}, 'LineWidth', 1.3, 'DisplayName', sprintf('%.0f%%', alpha*100)); hold on;
end

figure(figPosErr);
subplot(3,1,1); grid on; xlim([0, 1.5]); ylabel('\theta(t) [rad]');
title('Punto 4: Posición angular en los 4 escenarios (detalle [0, 1.5] s)');
legend('Location', 'southeast');

subplot(3,1,2); grid on; xlim([0, 5]); ylabel('e_\theta(t) [rad]');
title('Error de posición e_\theta(t) = \theta - \theta_d (detalle [0, 5] s)');
legend('Location', 'northeast');

subplot(3,1,3); grid on; xlim([0, 5]); xlabel('Tiempo [s]'); ylabel('e_{\theta''}(t) [rad/s]');
title('Error de velocidad e_{\theta''}(t) = \theta'' - \theta''_d (detalle [0, 5] s)');
legend('Location', 'northeast');

figure(figMasa);
yline(m_real, 'k--', 'LineWidth', 1.6, 'DisplayName', 'm_{real} = 300 kg');
grid on; xlim([0, t_sim_end]); ylim([0, 480]);
xlabel('Tiempo [s]'); ylabel('Masa estimada [kg]');
title('Punto 4: Estimación de masa m_{est}(t) frente a m_{real} = 300 kg y valores m_{eq} = \alpha^2 m_{real}');
legend('Location', 'eastoutside');

figure(figVolt);
grid on; xlim([0, 3]);
xlabel('Tiempo [s]'); ylabel('V_{in}(t) [V]');
title('Punto 4: Voltaje de control V_{in}(t) (detalle del transitorio inicial [0, 3] s)');
legend('Location', 'northeast');
