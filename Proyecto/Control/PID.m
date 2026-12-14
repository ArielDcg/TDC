%% Diseno, Analisis y Validacion de Controlador PID (Aeropendulo - AS5600)
% Planta: Aeropendulo linealizado en multiples angulos (10..150 deg)
%         + polo dominante del actuador (tau_act = 0.06 s) + retardo Ts.
% Incluye:
%   1) Parametros fisicos y familia multimodelo para controlSystemDesigner.
%   2) Discretizacion exacta a la implementada en PID.cpp (ESP32, Ts = 5 ms).
%   3) Tabla de margenes discretos (GM, PM, wc, Ms, Mt) y ruido 1-LSB AS5600.
%   4) Simulacion NO LINEAL realista (actuador 0.06 s, saturacion, anti-windup, AS5600).
%   5) Lanzamiento opcional de controlSystemDesigner para iterar graficamente.
clear; clc; close all;

%% 0. Opciones de ejecucion
abrir_CSD     = false;   % Cambiar a true para abrir controlSystemDesigner al correr
mostrar_plots = true;    % Cambiar a false para correr solo reportes en consola

%% 1. Parametros fisicos de la planta y actuador (identicos a Hinfinito.m)
r        = 135.0e-3;          % Radio al motor [m]
lc       = 40.67e-3;          % Distancia al centro de masa [m]
I        = 3.2 * 382.232e-7;  % Inercia del brazo [kg*m^2]
m        = 30.00e-3;          % Masa del brazo [kg]
g        = 9.81;              % Gravedad [m/s^2]
B        = 6 * 0.0041;        % Friccion viscosa efectiva [N*s/m]
Tc       = 2.7425e-05;        % Torque minimo de friccion seca [N*m]
kuf      = 9.2568e-04;        % Ganancia lineal PWM -> fuerza [N/%PWM]
Kuf      = kuf;               % Alias compatible con modelos Simulink
tau_act  = 0.06;              % Polo dominante ESC + motor + helice [s]
Ts       = 0.005;             % Periodo de muestreo discreto [s] (200 Hz)

ThetaLin     = 50;                     % Angulo nominal de diseno [deg]
angulos_eval = [10, 50, 90, 120, 150]; % Puntos de operacion para robustez [deg]

%% 2. Planta linealizada de orden 3 (+ retardo) y familia multimodelo
s = tf('s');
z = tf('z', Ts);

% Aproximacion de Pade del retardo digital efectivo (~1.5*Ts: ZOH + computo)
[numD, denD] = pade(1.5 * Ts, 1);
G_delay = tf(numD, denD);

% Planta continua sin retardo (3er orden: pendulo + actuador) y con retardo
makeG_raw = @(angDeg) (kuf * (r / I)) / ...
    ((tau_act * s + 1) * (s^2 + (B * r^2 / I) * s + (m * g * lc * cosd(angDeg) / I)));
makeG_csd = @(angDeg) makeG_raw(angDeg) * G_delay;

% Planta de 2do orden (sin actuador, solo como referencia educativa)
G_2ord = (kuf * (r / I)) / (s^2 + (B * r^2 / I) * s + (m * g * lc * cosd(ThetaLin) / I));

% Planta nominal (50 deg) y arreglo multimodelo para controlSystemDesigner
G_nom = makeG_csd(ThetaLin);
G_all = makeG_csd(angulos_eval(1));
for k = 2:numel(angulos_eval)
    G_all = stack(1, G_all, makeG_csd(angulos_eval(k)));
end
G_all.SamplingGrid = struct('Angulo_deg', angulos_eval(:));

fprintf('=== Polos en Lazo Abierto (Orden 3, tau_act = %.0f ms) ===\n', tau_act * 1000);
for ang = angulos_eval
    p = pole(makeG_raw(ang));
    fprintf('  theta = %3d deg : polos = [%s]\n', ang, strjoin(arrayfun(@(x) sprintf('%+.2f%+.2fj', real(x), imag(x)), p, 'UniformOutput', false), ', '));
end

%% 3. Controlador PID candidato (EDITA ESTOS 4 PARAMETROS PARA ITERAR)
% --- [1] PID FINAL en menu ESP32 (ajuste 1a: Suave/Equilibrado, estable 10..165 deg) ---
Kp = 98.0;
Ki = 150.0;
Kd = 14.5;
N  = 150.0;

% --- Baseline previo validado en hardware (278fad1 + N=150, Ts=5 ms) ---
% Kp = 94.008;
% Ki = 188.016;
% Kd = 11.751;
% N  = 150.0;

% --- [1b] Nuevo ajuste fino sobre [1] (Firme/Rapido, menor ITAE global) ---
% Kp = 100.0; Ki = 160.0; Kd = 15.0; N = 150.0;

% --- Anteriores 1a / 1b (conservados comentados como referencia) ---
% Kp = 120.0; Ki = 180.0; Kd = 16.0; N = 180.0;  % Anterior 1a (Kp120)
% Kp = 100.0; Ki =  90.0; Kd = 16.0; N = 220.0;  % Anterior 1b (Kp100 max PM)

% --- Referencia historica que oscilaba a ~1.9 Hz (para comparar) ---
% Kp = 85.4038; Ki = 179.7975; Kd = 7.853; N = 1e9;

% Controlador continuo (para controlSystemDesigner)
C_pid = Kp + Ki / s + Kd * (N * s) / (s + N);

% Controlador discreto EXACTO al implementado en PID.cpp:
%   Integral[k] = Integral[k-1] + Ki*Ts*e[k]        -> (Ki*Ts) * z / (z - 1)
%   Derivada[k] = a*(e[k] - e[k-1]) + b*Derivada[k-1], a = Kd*N/(1+N*Ts), b = 1/(1+N*Ts)
a_d = (Kd * N) / (1.0 + N * Ts);
b_d = 1.0 / (1.0 + N * Ts);
C_p_d = tf(Kp, 1, Ts);
C_i_d = tf([Ki * Ts, 0], [1, -1], Ts);
C_d_d = tf([a_d, -a_d], [1, -b_d], Ts);
C_pid_d = minreal(C_p_d + C_i_d + C_d_d);

% Ruido de cuantizacion en la derivada por 1 LSB del AS5600 (12 bits)
lsb_rad = 2 * pi / 4096;
du_1lsb_pwm = a_d * lsb_rad;

jw2 = 1j * 2 * pi * 2.0;
C_at_2Hz = evalfr(C_pid, jw2);
fprintf('\n=== PID Candidato (Kp=%.4f, Ki=%.4f, Kd=%.4f, N=%.1f, Ts=%.1f ms) ===\n', ...
    Kp, Ki, Kd, N, Ts * 1000);
fprintf('  Filtro D discreto: a = %.2f, b = %.4f | Golpe 1-LSB AS5600 = %.2f %%PWM\n', ...
    a_d, b_d, du_1lsb_pwm);
fprintf('  Respuesta a 2.0 Hz: |C| = %.1f %%PWM/rad | Fase = %+.1f deg\n', ...
    abs(C_at_2Hz), rad2deg(angle(C_at_2Hz)));

%% 4. Analisis de estabilidad y margenes discretos multi-angulo
fprintf('\n=== Margenes Discretos (ZOH Ts = %.1f ms + z^-1 de computo) ===\n', Ts * 1000);
fprintf('  %-8s | %-7s | %-9s | %-9s | %-9s | %-7s | %-7s\n', ...
    'Angulo', 'Estable', 'GM_HF(dB)', 'PM(deg)', 'wc(rad/s)', 'Ms', 'Mt');
fprintf('  %s\n', repmat('-', 1, 72));

w_grid = logspace(-1, log10(pi / Ts * 0.95), 600);
L_cells = cell(size(angulos_eval));
S_cells = cell(size(angulos_eval));
T_cells = cell(size(angulos_eval));

for idx = 1:numel(angulos_eval)
    ang = angulos_eval(idx);
    Gd = c2d(makeG_raw(ang), Ts, 'zoh') * z^(-1);
    Ld = minreal(C_pid_d * Gd);
    Sd = minreal(feedback(1, Ld));
    Td = minreal(feedback(Ld, 1));
    L_cells{idx} = Ld;
    S_cells{idx} = Sd;
    T_cells{idx} = Td;

    est = isstable(Td);
    if est
        am = allmargin(Ld);
        if isempty(am.GainMargin)
            gm_hf = Inf;
        else
            hfMask = am.GMFrequency > 5;
            if any(hfMask)
                gm_hf = min(20 * log10(am.GainMargin(hfMask)));
            else
                gm_hf = min(20 * log10(am.GainMargin));
            end
        end
        if isempty(am.PhaseMargin)
            pm_min = Inf;
            wc_pm  = NaN;
        else
            [pm_min, iPm] = min(am.PhaseMargin);
            wc_pm = am.PMFrequency(iPm);
        end
        Ms = max(abs(squeeze(freqresp(Sd, w_grid))));
        Mt = max(abs(squeeze(freqresp(Td, w_grid))));
        fprintf('  %3d deg  |   SI    |  %7.2f  |  %7.2f  |  %7.2f  |  %5.2f  |  %5.2f\n', ...
            ang, gm_hf, pm_min, wc_pm, Ms, Mt);
    else
        fprintf('  %3d deg  |   NO    |     ---   |     ---   |     ---   |    ---  |    ---\n', ang);
    end
end

%% 5. Simulacion NO LINEAL realista (actuador 0.06 s, AS5600 12-bit, AW clamping)
% Secuencia identica a las pruebas en banco: escalones 45->65->90->120 + rampa a 155 deg
T_sim   = 24.0;
subStep = 10;                 % Subpasos RK4 por cada Ts (dt = 0.5 ms)
dt_rk   = Ts / subStep;
N_steps = round(T_sim / Ts);

t_log   = (0:N_steps-1)' * Ts;
ref_deg = zeros(N_steps, 1);
th_deg  = zeros(N_steps, 1);
om_dps  = zeros(N_steps, 1);
u_log   = zeros(N_steps, 1);
uraw_log = zeros(N_steps, 1);

% Estados fisicos: x = [theta_rad; omega_rad_s; u_act_pct]
x = [0.0; 0.0; 0.0];
Int_st = 0.0;
D_st   = 0.0;
last_e = 0.0;
first_step = true;
u_hold = 0.0;   % Retardo de 1 muestra entre lectura y aplicacion
ref_cur_deg = 0.0;

plant_ode = @(xs, u_cmd) [ ...
    xs(2); ...
    (r * kuf * xs(3) - m * g * lc * sin(xs(1)) - B * r^2 * xs(2) - Tc * tanh(xs(2) / 0.05)) / I; ...
    (u_cmd - xs(3)) / tau_act ];

for k = 1:N_steps
    tk = t_log(k);
    % Perfil de referencia: 0-5s: 45, 5-9.5s: 65, 9.5-14s: 90, 14-19s: 120, 19-24s: rampa 15 deg/s -> 155
    if tk < 5.0
        ref_cur_deg = 45.0;
    elseif tk < 9.5
        ref_cur_deg = 65.0;
    elseif tk < 14.0
        ref_cur_deg = 90.0;
    elseif tk < 19.0
        ref_cur_deg = 120.0;
    else
        ref_cur_deg = min(155.0, ref_cur_deg + 15.0 * Ts);
    end

    % Cuantizacion realista del AS5600 (12 bits = 0.0879 deg)
    ang_meas = round(x(1) / lsb_rad) * lsb_rad;
    ref_rad  = deg2rad(ref_cur_deg);
    err      = ref_rad - ang_meas;
    if first_step
        last_e = err;
        first_step = false;
    end

    % Ley PID identica a PID.cpp (derivada sobre error + anti-windup clamping)
    D_st = a_d * (err - last_e) + b_d * D_st;
    P_st = Kp * err;
    next_Int = Int_st + Ki * err * Ts;
    u_try = P_st + next_Int + D_st;
    if ~((u_try > 100.0 && err > 0.0) || (u_try < 0.0 && err < 0.0))
        Int_st = next_Int;
    end
    u_raw = P_st + Int_st + D_st;
    u_sat = min(100.0, max(0.0, u_raw));
    % Cuantizacion PWM 8-bit del ESP32 (0..255)
    u_pwm = round(u_sat * 2.55) / 2.55;
    last_e = err;

    % Registro
    ref_deg(k)  = ref_cur_deg;
    th_deg(k)   = rad2deg(x(1));
    om_dps(k)   = rad2deg(x(2));
    u_log(k)    = u_pwm;
    uraw_log(k) = u_raw;

    % Integracion RK4 de la planta no lineal en [t_k, t_k + Ts] con u_hold (1 muestra de retardo)
    for j = 1:subStep
        k1 = plant_ode(x, u_hold);
        k2 = plant_ode(x + 0.5 * dt_rk * k1, u_hold);
        k3 = plant_ode(x + 0.5 * dt_rk * k2, u_hold);
        k4 = plant_ode(x + dt_rk * k3, u_hold);
        x = x + (dt_rk / 6.0) * (k1 + 2*k2 + 2*k3 + k4);
        % Topes mecanicos fisicos [0, 175] deg
        if x(1) < 0 && x(2) < 0, x(1) = 0; x(2) = 0; end
        if x(1) > deg2rad(175) && x(2) > 0, x(1) = deg2rad(175); x(2) = 0; end
    end
    u_hold = u_pwm;
end

% Metricas por tramo de la simulacion no lineal
tramos = { ...
    'Escalon 0->45',    0.0,  5.0,  45.0; ...
    'Escalon 45->65',   5.0,  9.5,  65.0; ...
    'Escalon 65->90',   9.5, 14.0,  90.0; ...
    'Escalon 90->120', 14.0, 19.0, 120.0; ...
    'Rampa 120->155',  19.0, 24.0, 155.0 };

fprintf('\n=== Simulacion No Lineal Discreta (actuador 0.06 s + AS5600 + AW) ===\n');
for i = 1:size(tramos, 1)
    nm = tramos{i, 1}; t0 = tramos{i, 2}; t1 = tramos{i, 3}; rf = tramos{i, 4};
    idxT = (t_log >= t0) & (t_log < t1);
    idxTail = (t_log >= t1 - 1.5) & (t_log < t1);
    os_deg = max(th_deg(idxT)) - rf;
    ang_m  = mean(th_deg(idxTail));
    ang_pp = max(th_deg(idxTail)) - min(th_deg(idxTail));
    u_m    = mean(u_log(idxTail));
    u_pp   = max(u_log(idxTail)) - min(u_log(idxTail));
    sat_n  = sum(u_log(idxT) >= 99.5 | u_log(idxT) <= 0.5);
    fprintf('  %-15s | OS = %+6.2f deg | Cola ang = %6.2f (pp=%.2f deg) | PWM = %5.1f%% (pp=%.2f%%) | sat=%d\n', ...
        nm, os_deg, ang_m, ang_pp, u_m, u_pp, sat_n);
end

%% 6. Graficas de analisis y simulacion no lineal
if mostrar_plots
    % Figura 1: Bode lazo abierto + Sensibilidad S y T en todos los angulos
    figure('Name', 'PID - Analisis Frecuencial Multi-Angulo', 'Color', 'w');
    subplot(2, 1, 1); hold on; grid on;
    for idx = 1:numel(angulos_eval)
        [mag, ~] = bode(L_cells{idx}, w_grid);
        semilogx(w_grid, 20 * log10(squeeze(mag)), 'LineWidth', 1.3, ...
            'DisplayName', sprintf('\\theta = %d^\\circ', angulos_eval(idx)));
    end
    yline(0, 'k--'); xline(1 / tau_act, 'r:', '1/\tau_{act}');
    ylabel('Magnitud |L(j\omega)| [dB]'); title('Lazo Abierto Discreto L(z) por Angulo');
    legend('Location', 'southwest');

    subplot(2, 1, 2); hold on; grid on;
    for idx = 1:numel(angulos_eval)
        [magS, ~] = bode(S_cells{idx}, w_grid);
        semilogx(w_grid, 20 * log10(squeeze(magS)), 'LineWidth', 1.3, ...
            'DisplayName', sprintf('S (%d^\\circ)', angulos_eval(idx)));
    end
    yline(20 * log10(2.0), 'r--', 'M_s = 2 (6 dB)');
    xlabel('Frecuencia [rad/s]'); ylabel('|S(j\omega)| [dB]');
    title('Sensibilidad |S(z)| (pico <= 6 dB evita oscilacion a ~2 Hz)');
    legend('Location', 'southeast');

    % Figura 2: Respuesta no lineal completa
    figure('Name', 'PID - Simulacion No Lineal Realista', 'Color', 'w');
    subplot(2, 1, 1); hold on; grid on;
    plot(t_log, ref_deg, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Referencia');
    plot(t_log, th_deg,  'b-',  'LineWidth', 1.4, 'DisplayName', 'Angulo \theta');
    ylabel('Angulo [deg]'); title(sprintf('PID No Lineal (Kp=%.2f, Ki=%.2f, Kd=%.2f, N=%.0f)', Kp, Ki, Kd, N));
    legend('Location', 'northwest');

    subplot(2, 1, 2); hold on; grid on;
    plot(t_log, u_log, 'r-', 'LineWidth', 1.2, 'DisplayName', 'PWM saturado [%]');
    plot(t_log, min(120, max(-20, uraw_log)), 'Color', [0.6 0.6 0.6], 'LineStyle', ':', 'DisplayName', 'u sin saturar');
    xlabel('Tiempo [s]'); ylabel('Control [%]'); ylim([-10, 110]);
    legend('Location', 'northeast');
end

%% 7. Resumen para copiar a PID.cpp y apertura opcional de Control System Designer
fprintf('\n=== Bloque listo para Proyecto/Control/Codigo_proyecto/src/PID.cpp ===\n');
fprintf('constexpr uint32_t PID_TS_US = %dUL;  // %.0f Hz (Ts = %.1f ms)\n', round(Ts * 1e6), 1 / Ts, Ts * 1000);
fprintf('constexpr double PID_TS_S = %.4f;\n', Ts);
fprintf('double N  = %.1f;\n', N);
fprintf('double Kp = %.4f;\n', Kp);
fprintf('double Ki = %.4f;\n', Ki);
fprintf('double Kd = %.4f;\n', Kd);

if abrir_CSD
    fprintf('\nAbriendo Control System Designer con familia multimodelo [%s] deg...\n', num2str(angulos_eval));
    controlSystemDesigner({'rlocus', 'bode', 'step'}, G_all, C_pid);
end
