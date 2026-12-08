%% Punto 2 - Control por Dinámica Inversa y Planificación de Trayectorias
% Evalúa el modelo corregido Punto2_DinamicaInversa.slx en tres ensayos:
%   A) Seguimiento nominal (Punto 2.3): kp = 100, kd = 20, m_real = m_nom = 50 kg
%   B) Efecto de modificar Kp y Kd (Punto 2.4): con error inicial theta(0) = -0.15 rad
%   C) Incertidumbre en masa (Punto 2.5): m_nom = 50 kg vs m_real = 50, 100, 300 kg

clear -except out.thf ; clc; close all;

scriptDir = fileparts(mfilename('fullpath'));
if ~isempty(scriptDir)
    addpath(scriptDir);
    addpath(fullfile(scriptDir, '..', 'Base'));
end


%% 1. Parámetros nominales y trayectoria de 5to orden (0 -> pi/6 en [0, 0.5] s)
ParametrosMotor;

% t0 = 0;   tf = 0.5;
% th0 = 0;  thf = pi/6;
% A_traj = [t0^5,     t0^4,    t0^3,   t0^2, t0, 1;
%           tf^5,     tf^4,    tf^3,   tf^2, tf, 1;
%           5*t0^4,   4*t0^3,  3*t0^2, 2*t0,  1, 0;
%           5*tf^4,   4*tf^3,  3*tf^2, 2*tf,  1, 0;
%           20*t0^3, 12*t0^2,  6*t0,      2,  0, 0;
%           20*tf^3, 12*tf^2,  6*tf,      2,  0, 0];
% b_traj = [th0; thf; 0; 0; 0; 0];
% p   = linsolve(A_traj, b_traj);
% dp  = polyder(p);
% ddp = polyder(dp);

mdl = 'Modelo_Punto2_DinamicaInversa_2023';
if ~exist(fullfile(scriptDir, [mdl '.slx']), 'file') && exist(fullfile(scriptDir, [mdl '_2023.slx']), 'file')
    mdl = [mdl '_2023'];
end

%% ========================================================================
%  ENSAYO A (Punto 2.3): Seguimiento nominal (m_real = m_nom = 50 kg)
%  ========================================================================
m_real    = 50;
x0_planta = [0; 0];
kp = 100; kd = 20;

outA  = sim(mdl, 'StopTime', '2');
tA    = outA.get('theta').Time;
thA   = outA.get('theta').Data;
thAd  = interp1(outA.get('theta_des').Time, outA.get('theta_des').Data, tA, 'linear', 'extrap');
thpA  = outA.get('thetap').Data;
thpAd = interp1(outA.get('thetap_des').Time, outA.get('thetap_des').Data, tA, 'linear', 'extrap');
e1A   = outA.get('e_theta').Data;
e2A   = outA.get('e_thetap').Data;

fprintf('=== Ensayo A: Seguimiento Nominal (kp=100, kd=20, m_real=m_nom=50 kg) ===\n');
fprintf('max |e_theta| = %.3e rad, max |e_thetap| = %.3e rad/s\n\n', max(abs(e1A)), max(abs(e2A)));

figure('Name', 'Punto 2.3 - Seguimiento Nominal', 'Color', 'w');
subplot(2,1,1);
plot(tA, thAd, 'k--', 'LineWidth', 1.7); hold on;
plot(tA, thA, 'b-', 'LineWidth', 1.4);
grid on; ylabel('\theta(t) [rad]');
title('Punto 2.3: Seguimiento nominal por dinámica inversa (m_{real} = m_{nom} = 50 kg)');
legend('\theta_d(t) deseada', '\theta(t) real', 'Location', 'southeast');

subplot(2,1,2);
plot(tA, thpAd, 'k--', 'LineWidth', 1.7); hold on;
plot(tA, thpA, 'b-', 'LineWidth', 1.4);
grid on; xlabel('Tiempo [s]'); ylabel('\theta''(t) [rad/s]');
title('Seguimiento de velocidad angular (nominal)');
legend('\theta''_d(t) deseada', '\theta''(t) real', 'Location', 'northeast');

%% ========================================================================
%  ENSAYO B (Punto 2.4): Efecto de variar Kp y Kd (con x0 = [-0.15; 0] rad)
%  ========================================================================
m_real    = 50;
x0_planta = [-0.15; 0];   % Perturbación inicial para activar e(t) con planta nominal

pares_ganancias = [16, 10;     % Sobreamortiguado lento (wn=4, zeta=1.25)
                   100, 6;     % Subamortiguado oscilatorio (wn=10, zeta=0.30)
                   100, 20;    % Críticamente amortiguado (wn=10, zeta=1.00)
                   400, 40];   % Críticamente amortiguado rápido (wn=20, zeta=1.00)
etiquetas_B = { ...
    'K_p=16, K_d=10 (sobreamortiguado)', ...
    'K_p=100, K_d=6 (subamortiguado)', ...
    'K_p=100, K_d=20 (crítico \omega_n=10)', ...
    'K_p=400, K_d=40 (crítico \omega_n=20)'};
colores_B = {'m--', 'r-', 'b-', 'g-'};

fprintf('=== Ensayo B: Efecto de Kp y Kd (x0 = [-0.15; 0], m_real = 50 kg) ===\n');
figB1 = figure('Name', 'Punto 2.4 - Efecto de Kp y Kd (Posición)', 'Color', 'w');
figB2 = figure('Name', 'Punto 2.4 - Efecto de Kp y Kd (Errores)', 'Color', 'w');

for idx = 1:size(pares_ganancias, 1)
    kp = pares_ganancias(idx, 1);
    kd = pares_ganancias(idx, 2);
    outB = sim(mdl, 'StopTime', '2');
    tB   = outB.get('theta').Time;
    thB  = outB.get('theta').Data;
    e1B  = outB.get('e_theta').Data;
    e2B  = outB.get('e_thetap').Data;

    if idx == 1
        thBd = interp1(outB.get('theta_des').Time, outB.get('theta_des').Data, tB, 'linear', 'extrap');
        figure(figB1);
        plot(tB, thBd, 'k:', 'LineWidth', 1.8, 'DisplayName', '\theta_d(t) deseada'); hold on;
    end
    figure(figB1);
    plot(tB, thB, colores_B{idx}, 'LineWidth', 1.4, 'DisplayName', etiquetas_B{idx}); hold on;

    figure(figB2);
    subplot(2,1,1); plot(tB, e1B, colores_B{idx}, 'LineWidth', 1.4, 'DisplayName', etiquetas_B{idx}); hold on;
    subplot(2,1,2); plot(tB, e2B, colores_B{idx}, 'LineWidth', 1.4, 'DisplayName', etiquetas_B{idx}); hold on;

    fprintf('  %-38s -> max|e_th|=%.4f rad, e_th(2s)=%.3e rad, max|e_thp|=%.4f rad/s\n', ...
        etiquetas_B{idx}, max(abs(e1B)), e1B(end), max(abs(e2B)));
end

figure(figB1); grid on; xlabel('Tiempo [s]'); ylabel('\theta(t) [rad]');
title('Punto 2.4: Respuesta angular al variar K_p y K_d (\theta(0) = -0.15 rad)');
legend('Location', 'southeast');

figure(figB2);
subplot(2,1,1); grid on; ylabel('e_\theta(t) [rad]');
title('Punto 2.4: Error de posición al variar K_p y K_d'); legend('Location', 'southeast');
subplot(2,1,2); grid on; xlabel('Tiempo [s]'); ylabel('e_{\theta''}(t) [rad/s]');
title('Punto 2.4: Error de velocidad al variar K_p y K_d'); legend('Location', 'northeast');

%% ========================================================================
%  ENSAYO C (Punto 2.5): Incertidumbre de masa (m_real = 50, 100, 300 kg)
%  ========================================================================
x0_planta = [0; 0];
kp = 100; kd = 20;
masas_prueba = [50, 100, 300];
colores_C    = {'b-', 'r--', 'm-'};

fprintf('\n=== Ensayo C: Incertidumbre de Masa (m_nom = 50 kg, kp=100, kd=20) ===\n');
figC1 = figure('Name', 'Punto 2.5 - Incertidumbre de Masa (Errores)', 'Color', 'w');
figC2 = figure('Name', 'Punto 2.5 - Incertidumbre de Masa (Posición y Voltaje)', 'Color', 'w');

for idx = 1:length(masas_prueba)
    m_real = masas_prueba(idx);
    outC = sim(mdl, 'StopTime', '2');
    tC   = outC.get('theta').Time;
    thC  = outC.get('theta').Data;
    e1C  = outC.get('e_theta').Data;
    e2C  = outC.get('e_thetap').Data;
    VaC  = outC.get('Va_out').Data;

    e1_teorico = -(m_real - m_nom) * g * l * cos(out.thf.Data(end)) / (J * kp);
    lbl = sprintf('m_{real} = %d kg', m_real);

    if idx == 1
        thCd = interp1(outC.get('theta_des').Time, outC.get('theta_des').Data, tC, 'linear', 'extrap');
        figure(figC2); subplot(2,1,1);
        plot(tC, thCd, 'k:', 'LineWidth', 1.8, 'DisplayName', '\theta_d(t) deseada'); hold on;
    end

    figure(figC1);
    subplot(2,1,1); plot(tC, e1C, colores_C{idx}, 'LineWidth', 1.5, 'DisplayName', lbl); hold on;
    subplot(2,1,2); plot(tC, e2C, colores_C{idx}, 'LineWidth', 1.5, 'DisplayName', lbl); hold on;

    figure(figC2);
    subplot(2,1,1); plot(tC, thC, colores_C{idx}, 'LineWidth', 1.4, 'DisplayName', lbl); hold on;
    subplot(2,1,2); plot(tC, VaC, colores_C{idx}, 'LineWidth', 1.4, 'DisplayName', lbl); hold on;

    fprintf('  m_real = %3d kg -> max|e_th|=%.5f rad, e_th(2s)=%.5f rad (teor: %.5f rad), max|e_thp|=%.5f rad/s\n', ...
        m_real, max(abs(e1C)), e1C(end), e1_teorico, max(abs(e2C)));
end

figure(figC1);
subplot(2,1,1); grid on; ylabel('e_\theta(t) [rad]');
title('Punto 2.5: Error de posición con incertidumbre en masa (controlador m_{nom} = 50 kg)');
legend('Location', 'southwest');
subplot(2,1,2); grid on; xlabel('Tiempo [s]'); ylabel('e_{\theta''}(t) [rad/s]');
title('Punto 2.5: Error de velocidad con incertidumbre en masa');
legend('Location', 'southeast');

figure(figC2);
subplot(2,1,1); grid on; ylabel('\theta(t) [rad]');
title('Punto 2.5: Seguimiento angular bajo incertidumbre de masa');
legend('Location', 'southeast');
subplot(2,1,2); grid on; xlabel('Tiempo [s]'); ylabel('V_{in}(t) [V]');
title('Voltaje aplicado por el controlador nominal');
legend('Location', 'northeast');

%% Restaurar valores por defecto en el Workspace para uso manual del .slx
m_real    = 50;
x0_planta = [0; 0];
kp = 100; kd = 20;
