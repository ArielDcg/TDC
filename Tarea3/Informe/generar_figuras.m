%% Generar todas las figuras EPS (formato articulo) y metricas para el informe Tarea 3
clear; close all;

here   = fileparts(mfilename('fullpath'));
cd(here);
imgDir = fullfile(here, 'Imagenes');
pngDir = 'C:\Users\caden\.gemini\antigravity\brain\d6eae914-f27b-4b3e-9fbf-1905bed7fbae\scratch\figs';
if ~exist(imgDir, 'dir'), mkdir(imgDir); end
if ~exist(pngDir, 'dir'), mkdir(pngDir); end

addpath(fullfile(here, '..', 'Base'));
addpath(fullfile(here, '..', 'Punto2'));
addpath(fullfile(here, '..', 'Punto3'));
addpath(fullfile(here, '..', 'Punto4'));

% Estilo global tipo articulo
set(groot, ...
    'defaultTextInterpreter',          'latex', ...
    'defaultAxesTickLabelInterpreter', 'latex', ...
    'defaultLegendInterpreter',        'latex', ...
    'defaultAxesFontSize',             8, ...
    'defaultLineLineWidth',            1.1, ...
    'defaultAxesColor',                'w', ...
    'defaultFigureColor',              'w');

cAzul    = [0.000, 0.447, 0.741];
cNaranja = [0.850, 0.325, 0.098];
cVerde   = [0.466, 0.674, 0.188];
cMorado  = [0.494, 0.184, 0.556];

%% ========================================================================
%  PUNTO 2: Trayectoria, ganancias PD e incertidumbre de masa
%  ========================================================================
clearvars -except imgDir pngDir here cAzul cNaranja cVerde cMorado;
ParametrosMotor;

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

mdl = 'Modelo_Punto2_DinamicaInversa';

% --- Ensayo A: Seguimiento nominal ---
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
ddthA = polyval(ddp, tA) .* (tA <= 0.5);

fprintf('=== PUNTO 2A: Seguimiento nominal (kp=100, kd=20, m_real=50) ===\n');
fprintf('max|e_theta| = %.3e rad, max|e_thetap| = %.3e rad/s\n\n', max(abs(e1A)), max(abs(e2A)));

fig = figure('Units','centimeters','Position',[2 2 8.8 7.2],'Color','w','Visible','off');
tl = tiledlayout(3,1,'TileSpacing','compact','Padding','compact');

ax1 = nexttile;
plot(tA, thAd, 'k--', 'DisplayName', '$\theta_d$'); hold on;
plot(tA, thA, 'Color', cAzul, 'DisplayName', '$\theta$');
grid on; box on; xlim([0 1]); ylim([-0.04 0.60]);
ylabel('$\theta$ [rad]'); title('(a) Posici\''{o}n angular');
legend(ax1, 'Location', 'southeast');

nexttile;
plot(tA, thpAd, 'k--'); hold on;
plot(tA, thpA, 'Color', cAzul);
grid on; box on; xlim([0 1]); ylim([-0.15 2.2]);
ylabel('$\dot{\theta}$ [rad/s]'); title('(b) Velocidad angular');

nexttile;
plot(tA, ddthA, 'Color', cAzul);
grid on; box on; xlim([0 1]); ylim([-14.5 14.5]);
xlabel('Tiempo [s]'); ylabel('$\ddot{\theta}_d$ [$\mathrm{rad/s^2}$]');
title('(c) Aceleraci\''{o}n de referencia');

exportar(fig, 'p2_trayectoria', imgDir, pngDir);
close(fig);

% --- Ensayo B: Variacion de Kp y Kd ---
m_real    = 50;
x0_planta = [-0.15; 0];
pares     = [16, 10; 100, 6; 100, 20; 400, 40];
colB      = {cMorado, cNaranja, cAzul, cVerde};
etqB      = {'$K_p=16,\,K_d=10$', '$K_p=100,\,K_d=6$', '$K_p=100,\,K_d=20$', '$K_p=400,\,K_d=40$'};

fig = figure('Units','centimeters','Position',[2 2 8.8 7.5],'Color','w','Visible','off');
tl = tiledlayout(2,1,'TileSpacing','compact','Padding','compact');
axB1 = nexttile; hold on; grid on; box on;
axB2 = nexttile; hold on; grid on; box on;

fprintf('=== PUNTO 2B: Efecto de Kp y Kd (theta(0)=-0.15 rad) ===\n');
for idx = 1:size(pares, 1)
    kp = pares(idx, 1);
    kd = pares(idx, 2);
    outB = sim(mdl, 'StopTime', '2');
    tB   = outB.get('theta').Time;
    e1B  = outB.get('e_theta').Data;
    e2B  = outB.get('e_thetap').Data;

    plot(axB1, tB, e1B, 'Color', colB{idx}, 'DisplayName', etqB{idx});
    plot(axB2, tB, e2B, 'Color', colB{idx});
    fprintf('  Kp=%3d, Kd=%2d -> max|e_th|=%.4f rad, e_th(2s)=%.3e rad, max|e_thp|=%.4f rad/s\n', ...
        kp, kd, max(abs(e1B)), e1B(end), max(abs(e2B)));
end
xlim(axB1, [0 2]); ylim(axB1, [-0.17 0.08]);
ylabel(axB1, '$e_\theta$ [rad]');
title(axB1, '(a) Error de posici\''{o}n al variar $K_p$ y $K_d$');

xlim(axB2, [0 2]); ylim(axB2, [-0.45 2.3]);
xlabel(axB2, 'Tiempo [s]'); ylabel(axB2, '$e_{\dot\theta}$ [rad/s]');
title(axB2, '(b) Error de velocidad');

lgdB = legend(axB1, 'NumColumns', 2);
lgdB.Layout.Tile = 'south';

exportar(fig, 'p2_ganancias', imgDir, pngDir);
close(fig);

% --- Ensayo C: Incertidumbre de masa ---
x0_planta = [0; 0];
kp = 100; kd = 20;
masas = [50, 100, 300];
colC  = {cAzul, cNaranja, cMorado};

fig = figure('Units','centimeters','Position',[2 2 8.8 7.2],'Color','w','Visible','off');
tl = tiledlayout(2,1,'TileSpacing','compact','Padding','compact');
axC1 = nexttile; hold on; grid on; box on;
axC2 = nexttile; hold on; grid on; box on;

fprintf('\n=== PUNTO 2C: Incertidumbre de masa (m_nom=50 kg) ===\n');
for idx = 1:length(masas)
    m_real = masas(idx);
    outC = sim(mdl, 'StopTime', '2');
    tC   = outC.get('theta').Time;
    e1C  = outC.get('e_theta').Data;
    e2C  = outC.get('e_thetap').Data;
    e1_teor = -(m_real - m_nom) * g * l * cos(thf) / (J * kp);

    plot(axC1, tC, e1C, 'Color', colC{idx}, 'DisplayName', sprintf('$m_{\\mathrm{real}}=%d$ kg', m_real));
    plot(axC2, tC, e2C, 'Color', colC{idx});
    if m_real > m_nom
        yline(axC1, e1_teor, ':', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off');
    end
    fprintf('  m_real=%3d kg -> max|e_th|=%.5f rad, e_th(2s)=%.5f rad (teor: %.5f), max|e_thp|=%.5f rad/s\n', ...
        m_real, max(abs(e1C)), e1C(end), e1_teor, max(abs(e2C)));
end
xlim(axC1, [0 2]); ylim(axC1, [-0.032 0.004]);
ylabel(axC1, '$e_\theta$ [rad]');
title(axC1, '(a) Error de posici\''{o}n ($m_{\mathrm{nom}}=50$ kg)');

xlim(axC2, [0 2]); ylim(axC2, [-0.12 0.025]);
xlabel(axC2, 'Tiempo [s]'); ylabel(axC2, '$e_{\dot\theta}$ [rad/s]');
title(axC2, '(b) Error de velocidad');

lgdC = legend(axC1, 'Orientation', 'horizontal');
lgdC.Layout.Tile = 'south';

exportar(fig, 'p2_masas', imgDir, pngDir);
close(fig);

%% ========================================================================
%  PUNTO 3: Control adaptativo directo por Lyapunov (m_real = 300 kg)
%  ========================================================================
clearvars -except imgDir pngDir here cAzul cNaranja cVerde cMorado;

k = 0.149; J = 42.51; b = 0.01; R = 6; l = 0.05; g = 9.8;
m_real = 300;
m_hat0 = 50;

A_planta = [0, 1; 0, -(b*R + k^2)/(J*R)];
B_planta = [0, 0; k/(J*R), -1/J];
C_planta = eye(2);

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

kp = 100; kd = 20;
A = [0, 1; -kp, -kd];
B = [0; 1];
Q = eye(2);
P = lyap(A', Q);
Gamma_inv = 5e8;

out = sim('Modelo_Punto3_Adaptativo', 'StopTime', '20');
t      = out.get('theta').Time;
th     = out.get('theta').Data;
th_des = interp1(out.get('theta_des').Time, out.get('theta_des').Data, t, 'linear', 'extrap');
thp    = out.get('thetap').Data;
thp_d  = interp1(out.get('thetap_des').Time, out.get('thetap_des').Data, t, 'linear', 'extrap');
e1     = out.get('e_theta').Data;
e2     = out.get('e_thetap').Data;
m_est  = out.get('m_hat').Data;

[~, idx_p1] = max(abs(e1));
fprintf('\n=== PUNTO 3: Control Adaptativo (m_real=300 kg, m_hat0=50 kg) ===\n');
fprintf('P = [%.5f %.5f; %.5f %.5f], eig(P) = [%.5f, %.5f]\n', P(1,1), P(1,2), P(2,1), P(2,2), eig(P));
fprintf('pico e_theta = %.4e rad, e_theta(20s) = %.3e rad, max|e_thp| = %.4e rad/s, m_hat(20s) = %.4f kg\n', ...
    e1(idx_p1), e1(end), max(abs(e2)), m_est(end));

fig = figure('Units','centimeters','Position',[2 2 18 8.0],'Color','w','Visible','off');
tl = tiledlayout(2,3,'TileSpacing','compact','Padding','compact');

ax1 = nexttile(1);
plot(t, th_des, 'k--', 'DisplayName', '$\theta_d$'); hold on;
plot(t, th, 'Color', cAzul, 'DisplayName', '$\theta$');
grid on; box on; xlim([0 1.5]); ylim([-0.04 0.58]);
ylabel('$\theta$ [rad]'); title('(a) Posici\''{o}n angular');
legend(ax1, 'Location', 'southeast');

ax2 = nexttile(2);
plot(t, thp_d, 'k--', 'DisplayName', '$\dot{\theta}_d$'); hold on;
plot(t, thp, 'Color', cAzul, 'DisplayName', '$\dot{\theta}$');
grid on; box on; xlim([0 1.5]); ylim([-0.15 2.2]);
ylabel('$\dot{\theta}$ [rad/s]'); title('(b) Velocidad angular');
legend(ax2, 'Location', 'northeast');

ax3 = nexttile(3, [2 1]);
plot(t, m_est, 'Color', cAzul, 'DisplayName', '$\hat{m}(t)$'); hold on;
yline(m_real, 'k--', 'DisplayName', '$m_{\mathrm{real}}=300$ kg');
grid on; box on; xlim([0 20]); ylim([0 420]);
xlabel('Tiempo [s]'); ylabel('$\hat{m}$ [kg]');
title('(c) Estimaci\''{o}n de masa');
legend(ax3, 'Location', 'southeast');

ax4 = nexttile(4);
plot(t, e1, 'Color', cNaranja); hold on;
yline(0, 'k:', 'HandleVisibility', 'off');
grid on; box on; xlim([0 20]); ylim([-2.8e-3 0.5e-3]);
xlabel('Tiempo [s]'); ylabel('$e_\theta$ [rad]');
title('(d) Error de posici\''{o}n');

ax5 = nexttile(5);
plot(t, e2, 'Color', cMorado); hold on;
yline(0, 'k:', 'HandleVisibility', 'off');
grid on; box on; xlim([0 5]); ylim([-0.06 0.03]);
xlabel('Tiempo [s]'); ylabel('$e_{\dot\theta}$ [rad/s]');
title('(e) Error de velocidad');

exportar(fig, 'p3_resultados', imgDir, pngDir);
close(fig);

%% ========================================================================
%  PUNTO 4: Robustez frente a incertidumbre parametrica (80%-120%)
%  ========================================================================
clearvars -except imgDir pngDir here cAzul cNaranja cVerde cMorado;

k = 0.149; J = 42.51; b = 0.01; R = 6; l = 0.05; g = 9.8;
m_real = 300;
m_hat0 = 50;
C_planta = eye(2);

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

kp = 100; kd = 20;
A = [0, 1; -kp, -kd];
B = [0; 1];
P = lyap(A', eye(2));
Gamma_inv = 5e8;

mdl = 'Modelo_Punto4_Robustez';

factores  = [0.80, 0.90, 1.10, 1.20];
col4      = {cAzul, cVerde, cNaranja, cMorado};
t_sim_end = 25;

fig = figure('Units','centimeters','Position',[2 2 18 8.8],'Color','w','Visible','off');
tl = tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
ax1 = nexttile(1); hold on; grid on; box on;
ax2 = nexttile(2); hold on; grid on; box on;
ax3 = nexttile(3); hold on; grid on; box on;
ax4 = nexttile(4); hold on; grid on; box on;

fprintf('\n=== PUNTO 4: Robustez (k, J, g, l, R al 80%%-120%%) ===\n');
fprintf('%-9s | %-11s | %-12s | %-12s | %-10s | %-10s | %-11s\n', ...
    'Escenario', 'ts_pos(2%)', 'max|e_theta|', 'max|e_thp|', 'm_hat(tf)', 'm_eq=a^2*m', 'ts_mhat(2%)');
fprintf('%s\n', repmat('-', 1, 90));

for idx = 1:length(factores)
    alpha = factores(idx);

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

    i_pos = find(abs(th - thf) > 0.02 * thf, 1, 'last');
    ts_pos = 0; if ~isempty(i_pos), ts_pos = t(min(i_pos + 1, length(t))); end

    i_m = find(abs(m_est - m_eq_teorico) > 0.02 * abs(m_eq_teorico - m_hat0), 1, 'last');
    ts_mhat = 0; if ~isempty(i_m), ts_mhat = t(min(i_m + 1, length(t))); end

    fprintf('  %3.0f%%    | %7.4f s   | %.4e   | %.4e   | %6.2f kg  | %6.2f kg  | %7.3f s\n', ...
        alpha*100, ts_pos, max(abs(e1)), max(abs(e2)), m_est(end), m_eq_teorico, ts_mhat);

    lbl = sprintf('%.0f\\%%', alpha*100);
    if idx == 1
        th_d = interp1(out.get('theta_des').Time, out.get('theta_des').Data, t, 'linear', 'extrap');
        plot(ax1, t, th_d, 'k--', 'DisplayName', '$\theta_d$');
    end
    plot(ax1, t, th, 'Color', col4{idx}, 'DisplayName', lbl);
    plot(ax2, t, m_est, 'Color', col4{idx}, 'HandleVisibility', 'off');
    yline(ax2, m_eq_teorico, ':', 'Color', col4{idx}, 'HandleVisibility', 'off');
    plot(ax3, t, e1, 'Color', col4{idx}, 'HandleVisibility', 'off');
    plot(ax4, t, e2, 'Color', col4{idx}, 'HandleVisibility', 'off');
end

xlim(ax1, [0 1.5]); ylim(ax1, [-0.04 0.58]);
ylabel(ax1, '$\theta$ [rad]'); title(ax1, '(a) Posici\''{o}n angular');

yline(ax2, m_real, 'k--', 'DisplayName', '$m_{\mathrm{real}}=300$ kg');
xlim(ax2, [0 25]); ylim(ax2, [0 520]);
ylabel(ax2, '$\hat{m}$ [kg]'); title(ax2, '(b) Estimaci\''{o}n $\hat{m}(t)$ vs. $\alpha^2 m_{\mathrm{real}}$');
legend(ax2, 'Location', 'southeast');

xlim(ax3, [0 5]); ylim(ax3, [-5.8e-3 2.5e-3]);
xlabel(ax3, 'Tiempo [s]'); ylabel(ax3, '$e_\theta$ [rad]'); title(ax3, '(c) Error de posici\''{o}n');

xlim(ax4, [0 5]); ylim(ax4, [-0.095 0.055]);
xlabel(ax4, 'Tiempo [s]'); ylabel(ax4, '$e_{\dot\theta}$ [rad/s]'); title(ax4, '(d) Error de velocidad');

lgd = legend(ax1, 'Orientation', 'horizontal');
lgd.Layout.Tile = 'south';

exportar(fig, 'p4_resultados', imgDir, pngDir);
close(fig);

reset(groot);
fprintf('\nFiguras exportadas en: %s\n', imgDir);

%% Funcion local de exportacion
function exportar(fig, nombre, imgDir, pngDir)
    exportgraphics(fig, fullfile(imgDir, [nombre '.eps']), 'ContentType', 'vector', 'BackgroundColor', 'white');
    exportgraphics(fig, fullfile(pngDir, [nombre '.png']), 'Resolution', 200, 'BackgroundColor', 'white');
end
