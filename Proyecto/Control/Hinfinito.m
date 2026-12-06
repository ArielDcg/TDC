%% Diseno y Validacion de Controlador H-infinito MIMO (AS5600 + BMI160)
% Planta: Aeropendulo linealizado alrededor de ThetaLin = 50 deg + polo del actuador (0.06 s).
% Entradas medidas al controlador: e = [r_theta - theta; r_omega - omega] (2 canales).
% Integrado con HINFINITO_SIMULINK.slx y exportacion directa a Hinf_coefs.h (ESP32).
clear; clc; close all;

%% 1. Parametros fisicos de la planta y actuador
r = 135.0e-3;              % Radio al motor [m]
lc = 40.67e-3;             % Distancia al centro de masa [m]
I = 3.2 * 382.232e-7;      % Inercia del brazo [kg*m^2]
m = 30.00e-3;              % Masa del brazo [kg]
g = 9.81;                  % Gravedad [m/s^2]
ThetaLin = deg2rad(50);    % Punto de linealizacion [rad]

B = 6 * 0.0041;            % Friccion viscosa efectiva [N*s/m]
Tc = 2.7425e-05;           % Torque minimo de friccion [N*m]
kuf = 9.2568e-04;          % Ganancia lineal PWM -> fuerza [N/%PWM]
Kuf = kuf;                 % Alias requerido por HINFINITO_SIMULINK.slx
tau_act = 0.06;            % Polo dominante ESC + motor + helice [s]
Ts = 0.005;                % Periodo de muestreo discreto [s] (200 Hz)

%% 2. Modelo linealizado de orden 3 (estados: [theta; omega; u_act])
Ap = [0, 1, 0;
      -lc * g * m * cos(ThetaLin) / I, -B * r^2 / I, r * Kuf / I;
      0, 0, -1 / tau_act];
Bp = [0; 0; 1 / tau_act];
Cp = [1, 0, 0;
      0, 1, 0];
Dp = [0; 0];

Gp = ss(Ap, Bp, Cp, Dp);
Gp.u = 'u_p';
Gp.y = {'y_th', 'y_om'};

s = tf('s');
z = tf('z', Ts);

%% 3. Formulacion generalizada H-infinito y sintesis hinfsyn
% W1: Seguimiento, rechazo a perturbaciones y error estacionario casi nulo
M1 = 1.45;
wb1 = 7.0;
A1 = 1e-4;
W1 = tf([1 / M1, wb1], [1, wb1 * A1]);

% Wdu: Perturbacion de entrada -> evita cancelacion de resonancia e impulsa amortiguamiento con BMI160
kdu = 55;
Wdu = kdu * tf([1, 0], [1, wb1]);

% W2: Penalizacion de esfuerzo de control (baja en DC, roll-off cuadratico arriba de 5-12 rad/s)
W2 = 0.0050 * tf([1 / 5.0, 1], [1 / 400, 1]) * tf([1 / 12.0, 1], [1 / 400, 1]);

% W3: Sensibilidad complementaria T en alta frecuencia
W3 = tf([1 / 2.0, 35], [1 / 500, 150]);

% Pesos de ruido de sensores (AS5600 cuantizacion HF, BMI160 con filtro OSR4)
Wnth = tf([0.0035 / 50, 1e-6], [1 / 500, 1]);
Wnom = 0.018 * tf([1 / 20, 0.2], [1 / 500, 1]);

W1_ss   = ss(W1);   W1_ss.u   = 'e_th_true'; W1_ss.y   = 'z1';
W2_ss   = ss(W2);   W2_ss.u   = 'u';         W2_ss.y   = 'z2';
W3_ss   = ss(W3);   W3_ss.u   = 'y_th';      W3_ss.y   = 'z3';
Wdu_ss  = ss(Wdu);  Wdu_ss.u  = 'du';        Wdu_ss.y  = 'd_in';
Wnth_ss = ss(Wnth); Wnth_ss.u = 'n_th';      Wnth_ss.y = 'dn_th';
Wnom_ss = ss(Wnom); Wnom_ss.u = 'n_om';      Wnom_ss.y = 'dn_om';

sum_u  = sumblk('u_p = u + d_in');
sum_et = sumblk('e_th_true = r - y_th');
sum_em = sumblk('e_th = e_th_true - dn_th');
sum_eo = sumblk('e_om = -y_om - dn_om');

P = connect(Gp, W1_ss, W2_ss, W3_ss, Wdu_ss, Wnth_ss, Wnom_ss, ...
    sum_u, sum_et, sum_em, sum_eo, ...
    {'r', 'du', 'n_th', 'n_om', 'u'}, {'z1', 'z2', 'z3', 'e_th', 'e_om'});

[K_full, sys_CL, gam] = hinfsyn(P, 2, 1);
fprintf('=== Sintesis H-infinito (AS5600 + BMI160, con actuador 0.06 s) ===\n');
fprintf('gamma = %.4f | orden K_full = %d\n', gam, order(K_full));

%% 4. Reduccion a orden 4 en forma modal (x(1) = integrador desacoplado) y discretizacion
Km = modalreal(K_full);
fastModes = abs(eig(Km.A)) > 250;
K_no_fast = modred(Km, fastModes, 'MatchDC');

optsRed = balredOptions('StateElimMethod', 'MatchDC');
nRed = min(4, order(K_no_fast));
K_red = balred(K_no_fast, nRed, optsRed);
K_mod = canon(K_red, 'modal');

% Permutar estados para aislar el polo integrador real en la posicion 1 (x[0] en C++)
nMod = order(K_mod);
is1x1 = arrayfun(@(k) norm(K_mod.A(k, [1:k-1, k+1:nMod])) < 1e-10 && ...
    norm(K_mod.A([1:k-1, k+1:nMod], k)) < 1e-10, 1:nMod);
diagAbs = abs(diag(K_mod.A));
diagAbs(~is1x1) = inf;
[~, idxSlow] = min(diagAbs);
perm = [idxSlow, setdiff(1:nMod, idxSlow, 'stable')];
K1 = ss(K_mod.A(perm, perm), K_mod.B(perm, :), K_mod.C(:, perm), K_mod.D);
K = tf(K1);

K_discrete = c2d(K1, Ts, 'tustin');
[Ad, Bd, Cd, Dd] = ssdata(K_discrete);
decErr = norm(Ad(1, 2:end)) + norm(Ad(2:end, 1));

jw22 = 1j * 2 * pi * 2.2;
Kf22 = evalfr(K1, jw22);
ktot22 = Kf22(1, 1) + jw22 * Kf22(1, 2);
fprintf('Orden reducido N = %d | desacoplo modal x[0] = %.2e | min(Re(z)) = %.4f\n', ...
    order(K_discrete), decErr, min(real(pole(K_discrete))));
fprintf('Respuesta en f = 2.2 Hz: |K2| = %.2f %%PWM/(rad/s) | |K_tot| = %.1f %%PWM/rad\n', ...
    abs(Kf22(1, 2)), abs(ktot22));

%% 5. Validacion lineal multi-angulo, simulacion Simulink no lineal y exportacion a C++
fprintf('\n=== Margenes Discretos (ZOH Ts = %.1f ms + z^-1) ===\n', Ts * 1000);
for ang = [10, 50, 90, 120]
    Ga = kuf * (r / I) / ((tau_act * s + 1) * (s^2 + s * (B * r^2) / I + (lc * g * m * cosd(ang)) / I));
    Ld = (K_discrete(1, 1) * c2d(Ga, Ts, 'zoh') + K_discrete(1, 2) * c2d(s * Ga, Ts, 'zoh')) * z^(-1);
    if isstable(feedback(Ld, 1))
        am = allmargin(Ld);
        hfGMs = 20 * log10(am.GainMargin(am.GMFrequency > 5));
        if isempty(hfGMs), hfGMs = 20 * log10(am.GainMargin); end
        fprintf('  theta = %3d deg: ESTABLE | GM = %5.1f dB | PM = %5.1f deg\n', ...
            ang, min(hfGMs), min(am.PhaseMargin));
    else
        fprintf('  theta = %3d deg: INESTABLE\n', ang);
    end
end

scriptDir = fileparts(mfilename('fullpath'));
slxPath = fullfile(scriptDir, 'HINFINITO_SIMULINK.slx');
if isfile(slxPath)
    load_system(slxPath);
    set_param('HINFINITO_SIMULINK/Thetaref', 'After', '60');
    set_param('HINFINITO_SIMULINK', 'StopTime', '8.0');
    simOut = sim('HINFINITO_SIMULINK', 'ReturnWorkspaceOutputs', 'on');
    th_deg = rad2deg(simOut.simout.Data);
    t_sim = simOut.simout.Time;
    u_arr = simOut.u_sim.Data;
    os_pct = (max(th_deg) - 60) / 60 * 100;
    tailIdx = t_sim >= (t_sim(end) - 1.5);
    err_ss = abs(mean(th_deg(tailIdx)) - 60);
    u_pp = max(u_arr(tailIdx)) - min(u_arr(tailIdx));
    idxUn = find(abs(th_deg - 60) > 1.2, 1, 'last');
    ts_s = 0;
    if ~isempty(idxUn), ts_s = t_sim(idxUn); end
    fprintf('\n=== Simulink No Lineal (Escalon 60 deg) ===\n');
    fprintf('  Sobreimpulso = %.2f%% | ts(+-2%%) = %.2f s | err_final = %.3f deg | rizado u_pp = %.2f %%PWM\n', ...
        os_pct, ts_s, err_ss, u_pp);
    close_system('HINFINITO_SIMULINK', 0);
end

% Exportar coeficientes discretos a include/Hinf_coefs.h
headerPath = fullfile(scriptDir, 'Código_proyecto', 'include', 'Hinf_coefs.h');
if isfolder(fileparts(headerPath))
    uffAng = [8.1735, 11.8386, 14.9151, 18.5269, 21.4367, 24.2663, 27.2455, ...
              30.1025, 32.8270, 35.3755, 37.9949, 40.9216, 43.7255, 47.0567, ...
              50.0887, 53.4199, 56.0212, 59.0976, 63.97484545455, 69.01769393939, 76.69129880952];
    uffPwm = 10:4:90;

    fid = fopen(headerPath, 'w');
    assert(fid ~= -1, 'No se pudo abrir %s para escritura.', headerPath);
    fprintf(fid, '// Coeficientes del controlador H-infinito discreto generados por Hinfinito.m\n');
    fprintf(fid, '// Orden N = %d (modal: x[0] integrador desacoplado) | nu = %d (AS5600 + BMI160) | Tustin Ts = %.3f ms\n', ...
        size(Ad, 1), size(Bd, 2), Ts * 1000);
    fprintf(fid, '#pragma once\n\n#include <cstdint>\n\n');
    fprintf(fid, 'constexpr int HINF_N = %d;\n', size(Ad, 1));
    fprintf(fid, 'constexpr int HINF_NU = %d;\n', size(Bd, 2));
    fprintf(fid, 'constexpr double HINF_TS_S = %.12e;\n', Ts);
    fprintf(fid, 'constexpr uint32_t HINF_TS_US = %luUL;\n\n', round(Ts * 1e6));
    fprintf(fid, '// Feedforward desactivado (control integral H-inf cubre equilibrio sin exceso)\n');
    fprintf(fid, 'constexpr double HINF_UFF_GAIN = 0.0;\n');
    fprintf(fid, 'constexpr double HINF_TAU_FF_S = 0.0;\n\n');

    fprintf(fid, 'constexpr double HINF_AD[HINF_N][HINF_N] = {\n');
    for i = 1:size(Ad, 1)
        fprintf(fid, '    {%s}%s\n', strjoin(arrayfun(@(v) sprintf('%.12e', v), Ad(i, :), 'UniformOutput', false), ', '), ...
            ternaryStr(i < size(Ad, 1), ',', ''));
    end
    fprintf(fid, '};\n\n');

    fprintf(fid, 'constexpr double HINF_BD[HINF_N][HINF_NU] = {\n');
    for i = 1:size(Bd, 1)
        fprintf(fid, '    {%s}%s\n', strjoin(arrayfun(@(v) sprintf('%.12e', v), Bd(i, :), 'UniformOutput', false), ', '), ...
            ternaryStr(i < size(Bd, 1), ',', ''));
    end
    fprintf(fid, '};\n\n');

    fprintf(fid, 'constexpr double HINF_CD[HINF_N] = {%s};\n', ...
        strjoin(arrayfun(@(v) sprintf('%.12e', v), Cd, 'UniformOutput', false), ', '));
    fprintf(fid, 'constexpr double HINF_DD[HINF_NU] = {%s};\n\n', ...
        strjoin(arrayfun(@(v) sprintf('%.12e', v), Dd, 'UniformOutput', false), ', '));

    fprintf(fid, 'constexpr int UFF_N = %d;\n', numel(uffAng));
    fprintf(fid, 'constexpr double UFF_ANG_DEG[UFF_N] = {%s};\n', ...
        strjoin(arrayfun(@(v) sprintf('%.12e', v), uffAng, 'UniformOutput', false), ', '));
    fprintf(fid, 'constexpr double UFF_PWM[UFF_N] = {%s};\n', ...
        strjoin(arrayfun(@(v) sprintf('%.12e', v), uffPwm, 'UniformOutput', false), ', '));
    fclose(fid);
    fprintf('Exportado exitosamente: %s\n', headerPath);
end

if usejava('desktop')
    figure(1);
    Ga50 = kuf * (r / I) / ((tau_act * s + 1) * (s^2 + s * (B * r^2) / I + (lc * g * m * cos(ThetaLin)) / I));
    L50 = K1(1, 1) * Ga50 + K1(1, 2) * s * Ga50;
    margin(L50); grid on;
    title('Margenes en Lazo Abierto L(s) = (K_1 + s K_2) G_p(s) en 50^\circ');

    if exist('t_sim', 'var')
        figure(2);
        subplot(2, 1, 1); plot(t_sim, th_deg, 'LineWidth', 1.4); grid on;
        ylabel('\theta [deg]'); title('Respuesta Simulink No Lineal (Escalon 60^\circ)');
        subplot(2, 1, 2); plot(t_sim, u_arr, 'LineWidth', 1.4); grid on;
        ylabel('Control [% PWM]'); xlabel('Tiempo [s]');
    end
end

function out = ternaryStr(cond, a, b)
    if cond, out = a; else, out = b; end
end
