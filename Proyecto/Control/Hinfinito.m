%% Diseno H-infinito por Sensibilidad Mixta (augw: W1, W2, W3) - Aeropendulo
% Planta linealizada en ThetaLin = 125 deg (polo inestable -> evita cancelacion
% de resonancia y garantiza estabilidad robusta en todo el rango 10..160 deg),
% con polo de actuador (tau_act = 0.06 s) y retardo digital (1.5*Ts).
clear; clc; close all;

%% 1. Parametros fisicos de la planta y actuador
r        = 135.0e-3;          % radio al motor [m]
lc       = 40.67e-3;          % distancia al centro de masa [m]
I        = 3.2 * 382.232e-7;  % inercia brazo [kg*m^2]
m        = 30.00e-3;          % masa brazo [kg]
g        = 9.81;              % gravedad [m/s^2]
ThetaLin = deg2rad(125);      % punto de linealizacion robusto (10..160 deg)

B        = 6 * 0.0041;        % friccion viscosa efectiva [N*s/m]
Tc       = 2.7425e-05;        % torque minimo de friccion [N*m]
kuf      = 9.2568e-04;        % ganancia lineal PWM -> empuje [N/%PWM]
Kuf      = kuf;               % alias para modelos Simulink
tau_act  = 0.06;              % polo dominante ESC + motor + helice [s]
Ts       = 0.005;             % periodo de muestreo ESP32 [s] (200 Hz)

%% 2. Planta linealizada de orden 3 + retardo digital efectivo (1.5*Ts)
s = tf('s');
z = tf('z', Ts);

makeGa = @(angDeg) (kuf * (r / I)) / ...
    ((tau_act * s + 1) * (s^2 + (B * r^2 / I) * s + (lc * g * m * cosd(angDeg) / I)));

[numD, denD] = pade(1.5 * Ts, 1);
G_delay = tf(numD, denD);
Gp = ss(makeGa(rad2deg(ThetaLin)) * G_delay);

%% 3. Pesos W1, W2, W3 y sintesis H-infinito con augw
% W1: seguimiento, rechazo a perturbaciones de baja frecuencia y error estacionario ~0
M1  = 1.5;
wb1 = 6.0;
A1  = 1e-4;
W1  = tf([1 / M1, wb1], [1, wb1 * A1]);

% W2: acota sigma_max(KS) -> robustez frente a saturacion Sat(u)=u-delta(u) y ruido HF
W2  = 0.0005 * tf([1 / 150, 1], [1 / 500, 1]);

% W3: acota T en alta frecuencia -> robustez frente a incertidumbre multiplicativa
W3  = tf([1 / 150, 0.05], [1 / 500, 1]);

augmented = augw(Gp, W1, W2, W3);
[K_full, sys_CL, gam, info] = hinfsyn(augmented, 1, 1); %#ok<ASGLU>
fprintf('=== Sintesis H-infinito (augw puro, ThetaLin = %.0f deg) ===\n', rad2deg(ThetaLin));
fprintf('gamma = %.4f | orden K_full = %d | K estable = %d\n', ...
    gam, order(K_full), ~any(real(pole(K_full)) > 1e-6));

%% 4. Eliminacion correcta de modos ultrarrapidos (> 220 rad/s) y forma modal (x[0] = integrador)
Km = modalreal(K_full);
nKm = size(Km.A, 1);
elim = false(1, nKm);
idx = 1;
while idx <= nKm
    if idx < nKm && (abs(Km.A(idx, idx + 1)) > 1e-10 || abs(Km.A(idx + 1, idx)) > 1e-10)
        if max(abs(eig(Km.A(idx:idx + 1, idx:idx + 1)))) > 220
            elim(idx:idx + 1) = true;
        end
        idx = idx + 2;
    else
        if abs(Km.A(idx, idx)) > 220
            elim(idx) = true;
        end
        idx = idx + 1;
    end
end
K_clean = modred(Km, elim, 'MatchDC');
K_mod   = canon(K_clean, 'modal');

% Aislar el polo integrador real en la posicion 1 (x[0] para anti-windup selectivo en Hinf.cpp)
nMod = order(K_mod);
is1x1 = arrayfun(@(k) norm(K_mod.A(k, [1:k-1, k+1:nMod])) < 1e-10 && ...
    norm(K_mod.A([1:k-1, k+1:nMod], k)) < 1e-10, 1:nMod);
diagAbs = abs(diag(K_mod.A));
diagAbs(~is1x1) = inf;
[~, idxSlow] = min(diagAbs);
perm = [idxSlow, setdiff(1:nMod, idxSlow, 'stable')];
K1 = ss(K_mod.A(perm, perm), K_mod.B(perm, :), K_mod.C(:, perm), K_mod.D);
K  = tf(K1);

%% 5. Verificacion en frecuencia, margenes discretos multi-angulo y simulacion no lineal
Sth = minreal(sys_CL(1, 1) / W1);
KSr = minreal(sys_CL(2, 1) / W2);
Tth = minreal(sys_CL(3, 1) / W3);
L   = minreal(K1 * Gp);

K_discrete = c2d(K1, Ts, 'tustin');
[Ad, Bd, Cd, Dd] = ssdata(K_discrete);
decErr = norm(Ad(1, 2:end)) + norm(Ad(2:end, 1));
lsb = 2 * pi / 4096;
du1 = abs(evalfr(K_discrete, -1)) * lsb;
fprintf('Orden reducido N = %d | desacoplo x[0] = %.2e | min(Re(z)) = %.4f | 1-LSB = %.2f %%PWM\n', ...
    order(K_discrete), decErr, min(real(pole(K_discrete))), du1);

fprintf('\n=== Margenes Discretos Multi-Angulo (ZOH Ts = %.1f ms + z^-1) ===\n', Ts * 1000);
w_grid = logspace(-1, log10(pi / Ts * 0.95), 400);
for ang = [10, 50, 90, 120, 150, 160]
    Ld = K_discrete * c2d(makeGa(ang), Ts, 'zoh') * z^(-1);
    if isstable(feedback(Ld, 1))
        am = allmargin(Ld);
        pm = min(am.PhaseMargin);
        hf = am.GMFrequency > 5;
        if any(hf), gm = min(20 * log10(am.GainMargin(hf)));
        else, gm = min(20 * log10(am.GainMargin)); end
        Ms = max(abs(squeeze(freqresp(feedback(1, Ld), w_grid))));
        fprintf('  %3d deg | ESTABLE   | PM = %5.1f deg | GM = %5.1f dB | Ms = %.2f\n', ang, pm, gm, Ms);
    else
        fprintf('  %3d deg | INESTABLE |\n', ang);
    end
end

% Simulacion no lineal discreta identica a Hinf.cpp (U_MAX = 100%, AS5600 12-bit, AW en x[0])
plant_ode = @(xs, u_cmd) [xs(2); ...
    (r * kuf * xs(3) - m * g * lc * sin(xs(1)) - B * r^2 * xs(2) - Tc * tanh(xs(2) / 0.05)) / I; ...
    (u_cmd - xs(3)) / tau_act];
T_sim = 24.0; Ns = round(T_sim / Ts); dtr = Ts / 10;
xp = [0; 0; 0]; xk = zeros(size(Ad, 1), 1); uh = 0; rcur = 0;
th_log = zeros(Ns, 1); ref_log = zeros(Ns, 1); u_log = zeros(Ns, 1); t_log = (0:Ns - 1)' * Ts;
for k = 1:Ns
    tk = t_log(k);
    if tk < 5,      rcur = 45;
    elseif tk < 11, rcur = min(90,  rcur + 15 * Ts);
    elseif tk < 17, rcur = min(120, rcur + 15 * Ts);
    else,           rcur = min(155, rcur + 15 * Ts);
    end
    e_th  = deg2rad(rcur) - round(xp(1) / lsb) * lsb;
    u_uns = Cd * xk + Dd * e_th;
    u_sat = min(100.0, max(0.0, u_uns));
    sat   = (u_uns > 100.0) || (u_uns < 0.0);
    xn    = Ad * xk + Bd * e_th;
    xk(2:end) = xn(2:end);
    freeze = sat && ((u_uns > 100.0 && Cd(1) * xn(1) > Cd(1) * xk(1)) || ...
                     (u_uns < 0.0   && Cd(1) * xn(1) < Cd(1) * xk(1)));
    if ~freeze, xk(1) = xn(1); end
    up = round(u_sat * 2.55) / 2.55;
    th_log(k) = rad2deg(xp(1)); ref_log(k) = rcur; u_log(k) = up;
    for j = 1:10
        k1 = plant_ode(xp, uh);
        k2 = plant_ode(xp + 0.5 * dtr * k1, uh);
        k3 = plant_ode(xp + 0.5 * dtr * k2, uh);
        k4 = plant_ode(xp + dtr * k3, uh);
        xp = xp + (dtr / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
        if xp(1) < 0 && xp(2) < 0, xp(1) = 0; xp(2) = 0; end
        if xp(1) > deg2rad(180) && xp(2) > 0, xp(1) = deg2rad(180); xp(2) = 0; end
    end
    uh = up;
end

fprintf('\n=== Simulacion No Lineal Discreta (45 step -> 90 -> 120 -> 155 ramp 15/s) ===\n');
segs = {'45 deg (step)', 0, 5, 45; '90 deg (ramp)', 5, 11, 90; '120 deg (ramp)', 11, 17, 120; '155 deg (ramp)', 17, 24, 155};
for si = 1:4
    idxS = t_log >= segs{si, 2} & t_log < segs{si, 3};
    idxT = t_log >= segs{si, 3} - 1.2 & t_log < segs{si, 3};
    fprintf('  %-15s | OS = %+5.2f deg | cola = %6.2f deg (pp = %.2f) | PWM = %5.1f%% (pp = %.1f%%)\n', ...
        segs{si, 1}, max(th_log(idxS)) - segs{si, 4}, mean(th_log(idxT)), ...
        max(th_log(idxT)) - min(th_log(idxT)), mean(u_log(idxT)), max(u_log(idxT)) - min(u_log(idxT)));
end

%% 6. Graficas
figure(1)
subplot(2, 2, 1), sigma(Sth, 1 / W1), grid on, title('S_\theta vs 1/W_1')
subplot(2, 2, 2), sigma(KSr, 1 / W2), grid on, title('KS vs 1/W_2')
subplot(2, 2, 3), sigma(Tth, 1 / W3), grid on, title('T_\theta vs 1/W_3')
subplot(2, 2, 4), step(Tth),          grid on, title('Escalón \theta (lineal)')

figure(2)
margin(L), grid on

figure(3)
subplot(2, 1, 1), plot(t_log, ref_log, 'k--', t_log, th_log, 'b', 'LineWidth', 1.3), grid on
ylabel('Angulo [deg]'), title('H-infinito en planta no lineal (AS5600 + actuador 60 ms + AW)'), legend('Ref', '\theta')
subplot(2, 1, 2), plot(t_log, u_log, 'r', 'LineWidth', 1.2), grid on
xlabel('Tiempo [s]'), ylabel('Control [%PWM]'), ylim([0 105])

%% 7. Exportacion automatica a ESP32 (Hinf_coefs.h)
K_discrete = exportar_Hinf_ESP32(K1, Ts, 'tustin');
