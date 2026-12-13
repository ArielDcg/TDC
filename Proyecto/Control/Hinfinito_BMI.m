%% Diseno H-infinito con BMI160 (theta + omega) - Aeropendulo
% Mismo modelo y mismos filtros W1, W2, W3 que Hinfinito.m, pero con un lazo
% interno de amortiguamiento sobre la velocidad angular medida por el BMI160:
%   u(t) = v(t) - Kw * omega_f(t)
% El controlador resultante tiene 2 entradas [e_theta; -omega] -> u y conserva
% el integrador lento desacoplado en x[0] para el anti-windup condicional.
clear; clc; close all;

%% 1. Parametros fisicos de la planta y actuador (igual que Hinfinito.m)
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
Kw       = 5.0;               % ganancia de amortiguamiento directo con BMI160 [%PWM/(rad/s)]

%% 2. Planta linealizada + filtro interno BMI160 (18.4 Hz) + lazo interno Kw
s = tf('s');

makeGa = @(ang) (kuf * (r / I)) / ...
    ((tau_act * s + 1) * (s^2 + (B * r^2 / I) * s + (lc * g * m * cosd(ang) / I)));

[numD, denD] = pade(1.5 * Ts, 1);
Gp = ss(makeGa(rad2deg(ThetaLin)) * tf(numD, denD));

[bg, ag] = butter(2, 2 * pi * 18.4, 's');
Gf = tf(bg, ag);
Gpw = ss(Gp.A, Gp.B, [Gp.C; Gp.C * Gp.A], [0; 0]);   % u -> [theta; omega]
Gin = minreal(ss(feedback(Gpw, [0, Kw * Gf]) * [1])); %#ok<NBRAK2>
Gin = minreal(ss(Gin(1)));                            % v -> theta con amortiguamiento BMI160

%% 3. Filtros de ponderacion W1, W2, W3 identicos a Hinfinito.m + mixsyn
M1 = 1.5; wb1 = 6.0; A1 = 1e-4;
W1 = tf([1 / M1, wb1], [1, wb1 * A1]);
W2 = 0.0005 * tf([1 / 150, 1], [1 / 500, 1]);
W3 = tf([1 / 150, 0.05], [1 / 500, 1]);

[K_full, sys_CL, gam] = mixsyn(Gin, W1, W2, W3);
fprintf('H-infinito + BMI160 (mixsyn + Kw=%.1f, ThetaLin=%.0f deg) | gamma = %.4f | orden = %d\n', ...
    Kw, rad2deg(ThetaLin), gam, order(K_full));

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
Ks = ss(K_mod.A(perm, perm), K_mod.B(perm, :), K_mod.C(:, perm), K_mod.D);

% Ensamble final de 2 entradas [e_theta; -omega] -> u = Ks*e_theta + Kw*(-omega)
K1 = ss(Ks.A, [Ks.B, zeros(nMod, 1)], Ks.C, [Ks.D, Kw]);

%% 5. Exportacion a ESP32 (header propio) y graficas de respuesta
exportarHeader = true;
rutaHeader = '';
if exportarHeader
    rutaHeader = fullfile(fileparts(mfilename('fullpath')), ['C', char(243), 'digo_proyecto'], ...
        'include', 'HinfBmi_coefs.h');
end
K_discrete = exportar_Hinf_ESP32(K1, Ts, 'tustin', rutaHeader);
[Ad, Bd, Cd, Dd] = ssdata(K_discrete);

Sth = minreal(sys_CL(1, 1) / W1);
KSr = minreal(sys_CL(2, 1) / W2);
Tth = minreal(sys_CL(3, 1) / W3);
L   = minreal(K1 * blkdiag(1, Gf) * Gpw);

figure(1)
subplot(2, 2, 1), sigma(Sth, 1 / W1), grid on, title('S_\theta vs 1/W_1')
subplot(2, 2, 2), sigma(KSr, 1 / W2), grid on, title('KS vs 1/W_2')
subplot(2, 2, 3), sigma(Tth, 1 / W3), grid on, title('T_\theta vs 1/W_3')
subplot(2, 2, 4), step(Tth),          grid on, title('Escalón \theta')

figure(2)
margin(L), grid on
