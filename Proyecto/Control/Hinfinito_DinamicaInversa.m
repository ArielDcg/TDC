%% H-infinito por Dinamica Inversa (linealizacion exacta por realimentacion)
% Ley de control: u(t) = u_Hinf(t) + kg * sin(theta(t))
% Con esta cancelacion estatica exacta de gravedad, la planta lineal nominal
% resulta independiente del punto de operacion theta*.
clear; clc; close all;

%% 1. Parametros fisicos de la planta
r       = 135.0e-3;            % radio al motor [m]
lc      = 40.67e-3;            % distancia al centro de masa [m]
I       = 3.2 * 382.232e-7;    % inercia del brazo [kg*m^2]
m       = 30.00e-3;            % masa del brazo [kg]
g       = 9.81;                % gravedad [m/s^2]
B       = 6 * 0.0041;          % friccion viscosa efectiva [N*s/m]
Tc      = 2.7425e-05;          % friccion seca efectiva [N*m]
kuf     = 9.2568e-04;          % ganancia PWM -> fuerza [N/%PWM]
Kuf     = kuf;
tau_act = 0.06;                % polo dominante del actuador [s]
Ts      = 0.005;               % periodo de muestreo ESP32 (200 Hz) [s]

kg = m * g * lc / (r * Kuf);   % ganancia de compensacion gravitacional [%PWM]
fprintf('Compensacion gravitacional estatica: kg = %.4f %%PWM (kg*sin(theta))\n', kg);

%% 2. Planta lineal nominal independiente del angulo (AS5600 + BMI160)
Ap = [0, 1, 0;
      0, -B * r^2 / I, r * Kuf / I;
      0, 0, -1 / tau_act];
Bp = [0; 0; 1 / tau_act];
Cp = [1, 0, 0;
      0, 1, 0];
Dp = [0; 0];

Gp_io  = ss(Ap, Bp, Cp, Dp, 'InputName', 'u_tot', 'OutputName', {'theta', 'omega'});
G_loop = ss(Ap, Bp, Cp, Dp);

%% 3. Planta generalizada (connect) con perturbacion de entrada Wdi y pesos H-infinito
M1  = 2.0;  wb1 = 3.5;  A1 = 1e-3;
W1  = tf([1 / M1, wb1], [1, wb1 * A1]);           % desempeno sobre error e_th = r - theta
W2  = 0.0060 * tf([1 / 12, 1], [1 / 160, 1]);     % esfuerzo de control u_Hinf
W3  = tf([1 / 28, 0.05], [1 / 560, 1]);           % atenuacion de T a alta frecuencia
Wdi = tf(5.5);                                    % perturbacion constante a la entrada (fuerza accion integral)
Wn1 = tf(2e-4);                                   % ruido AS5600
Wn2 = tf(0.022);                                  % ruido BMI160

W1.InputName  = 'e_th';  W1.OutputName  = 'z1';
W2.InputName  = 'u';     W2.OutputName  = 'z2';
W3.InputName  = 'theta'; W3.OutputName  = 'z3';
Wdi.InputName = 'du_in'; Wdi.OutputName = 'du';
Wn1.InputName = 'n1_in'; Wn1.OutputName = 'n1';
Wn2.InputName = 'n2_in'; Wn2.OutputName = 'n2';

P = connect(Gp_io, W1, W2, W3, Wdi, Wn1, Wn2, ...
    sumblk('u_tot = u + du'), ...
    sumblk('e_th = r_th - theta'), ...
    sumblk('ym1 = r_th - theta - n1'), ...
    sumblk('ym2 = -omega - n2'), ...
    {'r_th', 'du_in', 'n1_in', 'n2_in', 'u'}, {'z1', 'z2', 'z3', 'ym1', 'ym2'});

[K_full, sys_CL, gam, info] = hinfsyn(P, 2, 1);

%% 4. Reduccion modal segura (> 350 rad/s), ordenamiento de modos lentos y discretizacion
Km = modalreal(K_full);
Am = Km.A; nm = size(Am, 1);
elim = false(1, nm);
k = 1;
while k <= nm
    if k < nm && (abs(Am(k, k + 1)) > 1e-10 || abs(Am(k + 1, k)) > 1e-10)
        if max(abs(eig(Am(k:k + 1, k:k + 1)))) > 350, elim(k:k + 1) = true; end
        k = k + 2;
    else
        if abs(Am(k, k)) > 350, elim(k) = true; end
        k = k + 1;
    end
end
K_mod = modred(Km, elim, 'MatchDC');

% Colocar primero todos los modos reales 1x1 lentos (|p| < 1 rad/s) para anti-windup
nMod = order(K_mod);
is1x1 = arrayfun(@(j) norm(K_mod.A(j, [1:j - 1, j + 1:nMod])) < 1e-10 && ...
                      norm(K_mod.A([1:j - 1, j + 1:nMod], j)) < 1e-10, 1:nMod);
idxSlow = find(is1x1 & abs(diag(K_mod.A)).' < 1.0);
[~, ordSlow] = sort(abs(diag(K_mod.A(idxSlow, idxSlow))));
idxSlow = idxSlow(ordSlow);
nSlow = numel(idxSlow);
perm = [idxSlow, setdiff(1:nMod, idxSlow, 'stable')];

K1 = ss(K_mod.A(perm, perm), K_mod.B(perm, :), K_mod.C(:, perm), K_mod.D);
K_discrete = c2d(K1, Ts, 'tustin');
[Ad, Bd, Cd, Dd] = ssdata(K_discrete);

%% 5. Verificacion en frecuencia y estabilidad residual en todo el rango [10..170] deg
Su  = feedback(1, K1 * G_loop);
Gth = ss(Ap, Bp, [1, 0, 0], 0);
Tth = minreal(Gth * Su * K1(1));
Sth = minreal(1 - Tth);
KSr = minreal(Su * K1(1));
L   = minreal(K1 * G_loop);

am_nom = allmargin(L);
dm_nom = diskmargin(L);
fprintf('H-infinito Dinamica Inversa | gam = %.4f | N = %d | nSlow = %d\n', gam, nMod, nSlow);
fprintf('||W1*Sth||_inf = %.4f | ||W2*KSr||_inf = %.4f | ||W3*Tth||_inf = %.4f\n', ...
    norm(W1 * Sth, inf), norm(W2 * KSr, inf), norm(W3 * Tth, inf));
fprintf('Nominal: PM = %.1f deg @ %.1f rad/s | GM = %.1f dB | DM = %.2f\n', ...
    min(am_nom.PhaseMargin), am_nom.PMFrequency(end), 20 * log10(am_nom.GainMargin(end)), dm_nom.DiskMargin);
disp('Polos discretos K_discrete:'); disp(eig(Ad).');

[bg, ag] = butter(2, 2 * pi * 18.4, 's');
[Ag, Bg, Cg, Dg] = tf2ss(bg, ag);
Gsens = blkdiag(tf(1), tf(bg, ag));
z_del = tf(1, [1, 0], Ts);

fprintf('\n--- Robustez lineal residual (tau_act=0.06s + filtro BMI160 18.4Hz + retardo z^-1) ---\n');
for ang = [10, 50, 90, 120, 150, 170]
    th0 = deg2rad(ang);
    Ares = [0, 1, 0;
            -m * g * lc * cos(th0) / I, -B * r^2 / I, r * Kuf / I;
            (kg / tau_act) * cos(th0), 0, -1 / tau_act];
    Gres = ss(Ares, Bp, Cp, Dp);
    dm_a = diskmargin(K1 * Gres);
    am_a = allmargin(K1 * Gres);
    Gres_d = c2d(Gsens * Gres, Ts, 'zoh');
    rho_d = max(abs(eig(feedback(1, K_discrete * Gres_d * z_del).A)));
    fprintf('  ang=%3d deg | DM=%.2f | PM=%.1f deg | GM=%.1f dB | max|z|=%.5f\n', ...
        ang, dm_a.DiskMargin, min(am_a.PhaseMargin), 20 * log10(am_a.GainMargin(end)), rho_d);
end

figure(1)
subplot(2, 2, 1), sigma(Sth, 1 / W1), grid on, title('S_\theta vs 1/W_1')
subplot(2, 2, 2), sigma(KSr, 1 / W2), grid on, title('KS vs 1/W_2')
subplot(2, 2, 3), sigma(Tth, 1 / W3), grid on, title('T_\theta vs 1/W_3')
subplot(2, 2, 4), step(Tth),          grid on, title('Escalón nominal \theta')

figure(2)
margin(L), grid on

%% 6. Simulacion no lineal discreta (45 -> 65 -> 90 -> 120 -> 155 -> 170 -> 50 deg)
Tsim = 24.0;
Ns = round(Tsim / Ts);
t_vec = (0:Ns - 1) * Ts;
ref_deg = 45 * ones(1, Ns);
ref_deg(t_vec >= 3)  = 65;
ref_deg(t_vec >= 6)  = 90;
ref_deg(t_vec >= 10) = 120;
ref_deg(t_vec >= 14) = 155;
ref_deg(t_vec >= 18) = 170;
ref_deg(t_vec >= 21) = 50;

kuf_scales = [1.0, 1.2];
th_hist = zeros(numel(kuf_scales), Ns);
u_hist  = zeros(numel(kuf_scales), Ns);
ug_hist = zeros(numel(kuf_scales), Ns);

fprintf('\n--- Simulacion no lineal discreta (saturacion [0..100]%%PWM, sin(theta)) ---\n');
for scIdx = 1:numel(kuf_scales)
    Kuf_real = Kuf * kuf_scales(scIdx);
    th = deg2rad(45); om = 0; uact = (m * g * lc / (r * Kuf_real)) * sin(th);
    xg = [0; 0]; xk = zeros(nMod, 1);
    lsb = 2 * pi / 4096;

    for k = 1:Ns
        th_m = round(th / lsb) * lsb;
        om_m = Cg * xg + Dg * om;
        e = [deg2rad(ref_deg(k)) - th_m; -om_m];

        u_grav = kg * sin(th_m);
        u_uns  = u_grav + Cd * xk + Dd * e;
        u_sat  = min(max(u_uns, 0.0), 100.0);
        sat    = (u_uns > 100.0) || (u_uns < 0.0);

        xn = Ad * xk + Bd * e;
        xk(nSlow + 1:end) = xn(nSlow + 1:end);
        for j = 1:nSlow
            freeze = sat && ((u_uns > 100.0 && Cd(j) * xn(j) > Cd(j) * xk(j)) || ...
                             (u_uns < 0.0   && Cd(j) * xn(j) < Cd(j) * xk(j)));
            if ~freeze, xk(j) = xn(j); end
        end

        th_hist(scIdx, k) = rad2deg(th);
        u_hist(scIdx, k)  = u_sat;
        ug_hist(scIdx, k) = u_grav;

        dt = Ts / 5;
        for sub = 1:5
            y0 = [th; om; uact; xg];
            ode = @(y) [y(2);
                (r * Kuf_real * y(3) - B * r^2 * y(2) - Tc * tanh(y(2) / 0.02) - m * g * lc * sin(y(1))) / I;
                (u_sat - y(3)) / tau_act;
                Ag * y(4:5) + Bg * y(2)];
            k1_ = ode(y0);
            k2_ = ode(y0 + 0.5 * dt * k1_);
            k3_ = ode(y0 + 0.5 * dt * k2_);
            k4_ = ode(y0 + dt * k3_);
            y1  = y0 + (dt / 6) * (k1_ + 2 * k2_ + 2 * k3_ + k4_);
            th = y1(1); om = y1(2); uact = y1(3); xg = y1(4:5);
        end
    end

    idx_ss = [find(t_vec >= 5.5 & t_vec < 6), find(t_vec >= 9.5 & t_vec < 10), ...
              find(t_vec >= 13.5 & t_vec < 14), find(t_vec >= 17.5 & t_vec < 18), ...
              find(t_vec >= 20.5 & t_vec < 21), find(t_vec >= 23.5 & t_vec < 24)];
    err_ss = max(abs(th_hist(scIdx, idx_ss) - ref_deg(idx_ss)));
    fprintf('  Kuf x %.2f | max |error_ss| = %.3f deg | max theta = %.2f deg\n', ...
        kuf_scales(scIdx), err_ss, max(th_hist(scIdx, :)));
end

figure(3)
subplot(2, 1, 1)
plot(t_vec, ref_deg, 'k--', t_vec, th_hist(1, :), 'b', t_vec, th_hist(2, :), 'r', 'LineWidth', 1.2)
grid on, xlabel('Tiempo [s]'), ylabel('\theta [deg]')
legend('Referencia', 'K_{uf} nominal', 'K_{uf} +20%', 'Location', 'best')
title('Seguimiento no lineal H_\infty + Dinamica Inversa')
subplot(2, 1, 2)
plot(t_vec, u_hist(1, :), 'b', t_vec, ug_hist(1, :), 'g--', t_vec, u_hist(2, :), 'r:', 'LineWidth', 1.1)
grid on, xlabel('Tiempo [s]'), ylabel('Control [%PWM]')
legend('u total (nom)', 'u_{grav} = k_g sin(\theta)', 'u total (+20% K_{uf})', 'Location', 'best')

%% 7. Exportacion automatica de coeficientes a HinfInv_coefs.h
exportarHeader = true;
if exportarHeader
    baseDir = fileparts(mfilename('fullpath'));
    rutaHeader = fullfile(baseDir, ['C', char(243), 'digo_proyecto'], 'include', 'HinfInv_coefs.h');
    [N, nu] = size(Bd);
    fid = fopen(rutaHeader, 'w');
    assert(fid >= 0, 'No se pudo abrir %s para escritura.', rutaHeader);
    cleanupObj = onCleanup(@() fclose(fid));

    fprintf(fid, '// Coeficientes del controlador H-infinito por Dinamica Inversa (Hinfinito_DinamicaInversa.m)\n');
    fprintf(fid, '// Orden N = %d | Modos lentos (AW) = %d | nu = %d | Tustin Ts = %.3f ms\n', N, nSlow, nu, Ts * 1000);
    fprintf(fid, '#pragma once\n\n#include <cstdint>\n\n');
    fprintf(fid, 'constexpr int HINF_INV_N = %d;\n', N);
    fprintf(fid, 'constexpr int HINF_INV_N_SLOW = %d;\n', nSlow);
    fprintf(fid, 'constexpr int HINF_INV_NU = %d;\n', nu);
    fprintf(fid, 'constexpr double HINF_INV_TS_S = %.12e;\n', Ts);
    fprintf(fid, 'constexpr uint32_t HINF_INV_TS_US = %dUL;\n', round(Ts * 1e6));
    fprintf(fid, 'constexpr double HINF_INV_KG_PWM = %.12e;\n\n', kg);

    fprintf(fid, 'constexpr double HINF_INV_AD[HINF_INV_N][HINF_INV_N] = {\n');
    for i = 1:N
        sep = ','; if i == N, sep = ''; end
        fprintf(fid, '    {%s}%s\n', strjoin(arrayfun(@(v) sprintf('%.12e', v), Ad(i, :), 'UniformOutput', false), ', '), sep);
    end
    fprintf(fid, '};\n\n');

    fprintf(fid, 'constexpr double HINF_INV_BD[HINF_INV_N][HINF_INV_NU] = {\n');
    for i = 1:N
        sep = ','; if i == N, sep = ''; end
        fprintf(fid, '    {%s}%s\n', strjoin(arrayfun(@(v) sprintf('%.12e', v), Bd(i, :), 'UniformOutput', false), ', '), sep);
    end
    fprintf(fid, '};\n\n');

    fprintf(fid, 'constexpr double HINF_INV_CD[HINF_INV_N] = {%s};\n', ...
        strjoin(arrayfun(@(v) sprintf('%.12e', v), Cd(1, :), 'UniformOutput', false), ', '));
    fprintf(fid, 'constexpr double HINF_INV_DD[HINF_INV_NU] = {%s};\n', ...
        strjoin(arrayfun(@(v) sprintf('%.12e', v), Dd(1, :), 'UniformOutput', false), ', '));
    fprintf('\nExportado: %s\n', rutaHeader);
end
