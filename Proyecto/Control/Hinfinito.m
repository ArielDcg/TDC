%% Diseno H-infinito por Sensibilidad Mixta (W1, W2, W3) - Aeropendulo
clear; clc; close all;

%% 1. Parametros fisicos de la planta y actuador
r        = 135.0e-3;          % radio al motor [m]
lc       = 40.67e-3;          % distancia al centro de masa [m]
I        = 3.2 * 382.232e-7;  % inercia brazo [kg*m^2]
m        = 30.00e-3;          % masa brazo [kg]
g        = 9.81;              % gravedad [m/s^2]
ThetaLin = deg2rad(125);      % punto de linealizacion robusto (estable 10..160 deg)

B        = 6 * 0.0041;        % friccion viscosa efectiva [N*s/m]
Tc       = 2.7425e-05;        % torque minimo de friccion [N*m]
kuf      = 9.2568e-04;        % ganancia lineal PWM -> empuje [N/%PWM]
Kuf      = kuf;               % alias para Simulink
tau_act  = 0.06;              % polo dominante ESC + motor + helice [s]
Ts       = 0.005;             % periodo de muestreo ESP32 [s] (200 Hz)

%% 2. Planta linealizada de orden 3 + retardo digital efectivo (1.5*Ts)
s = tf('s');
z = tf('z', Ts);

makeGa = @(ang) (kuf * (r / I)) / ...
    ((tau_act * s + 1) * (s^2 + (B * r^2 / I) * s + (lc * g * m * cosd(ang) / I)));

[numD, denD] = pade(1.5 * Ts, 1);
Gp = ss(makeGa(rad2deg(ThetaLin)) * tf(numD, denD));

%% 3. Filtros de ponderacion W1, W2, W3 y sintesis directa con mixsyn
% W1: seguimiento y rechazo a perturbaciones en baja frecuencia (S)
M1 = 1.5; wb1 = 6.0; A1 = 1e-4;
W1 = tf([1 / M1, wb1], [1, wb1 * A1]);

% W2: acota sigma_max(KS) -> robustez ante saturacion Sat(u)=u-delta(u) y ruido HF
W2 = 0.0005 * tf([1 / 150, 1], [1 / 500, 1]);

% W3: acota T en alta frecuencia -> robustez ante incertidumbre multiplicativa
W3 = tf([1 / 150, 0.05], [1 / 500, 1]);

[K_full, sys_CL, gam] = mixsyn(Gp, W1, W2, W3);
fprintf('H-infinito (mixsyn, ThetaLin = %.0f deg) | gamma = %.4f | orden = %d\n', ...
    rad2deg(ThetaLin), gam, order(K_full));



%% 4. Reduccion de polos ultrarrapidos (> 220 rad/s) y orden modal (x[0] = integrador)
Km = modalreal(K_full);
nKm = size(Km.A, 1);
elim = false(1, nKm);
idx = 1;
while idx <= nKm
    if idx < nKm && (abs(Km.A(idx, idx + 1)) > 1e-10 || abs(Km.A(idx + 1, idx)) > 1e-10)
        elim(idx:idx + 1) = max(abs(eig(Km.A(idx:idx + 1, idx:idx + 1)))) > 220;
        idx = idx + 2;
    else
        elim(idx) = abs(Km.A(idx, idx)) > 220;
        idx = idx + 1;
    end
end
K_mod = canon(modred(Km, elim, 'MatchDC'), 'modal');

nMod = order(K_mod);
is1x1 = arrayfun(@(k) norm(K_mod.A(k, [1:k-1, k+1:nMod])) < 1e-10 && ...
    norm(K_mod.A([1:k-1, k+1:nMod], k)) < 1e-10, 1:nMod);
diagAbs = abs(diag(K_mod.A)); diagAbs(~is1x1) = inf;
[~, idxSlow] = min(diagAbs);
perm = [idxSlow, setdiff(1:nMod, idxSlow, 'stable')];
K1 = ss(K_mod.A(perm, perm), K_mod.B(perm, :), K_mod.C(:, perm), K_mod.D);
K  = tf(K1);

%% 5. Verificacion en frecuencia, margenes discretos y exportacion a ESP32
Sth = minreal(sys_CL(1, 1) / W1);
KSr = minreal(sys_CL(2, 1) / W2);
Tth = minreal(sys_CL(3, 1) / W3);
L   = minreal(K1 * Gp);

K_discrete = exportar_Hinf_ESP32(K1, Ts, 'tustin');
[Ad, Bd, Cd, Dd] = ssdata(K_discrete);

fprintf('\n=== Margenes Discretos Multi-Angulo (ZOH Ts = %.1f ms + z^-1) ===\n', Ts * 1000);
for ang = [10, 50, 90, 120, 150, 160]
    Ld = K_discrete * c2d(makeGa(ang), Ts, 'zoh') * z^(-1);
    am = allmargin(Ld);
    hf = am.GMFrequency > 5;
    if any(hf), gm = min(20 * log10(am.GainMargin(hf))); else, gm = min(20 * log10(am.GainMargin)); end
    fprintf('  %3d deg | Estable = %d | PM = %5.1f deg | GM = %5.1f dB\n', ...
        ang, isstable(feedback(Ld, 1)), min(am.PhaseMargin), gm);
end

figure(1)
subplot(2, 2, 1), sigma(Sth, 1 / W1), grid on, title('S_\theta vs 1/W_1')
subplot(2, 2, 2), sigma(KSr, 1 / W2), grid on, title('KS vs 1/W_2')
subplot(2, 2, 3), sigma(Tth, 1 / W3), grid on, title('T_\theta vs 1/W_3')
subplot(2, 2, 4), step(Tth),          grid on, title('Escalón \theta')

figure(2)
margin(L), grid on
