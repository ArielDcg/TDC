%% Diseno H-infinito MIMO por Sensibilidad Mixta (theta + omega) - Aeropendulo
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

%% 2. Planta linealizada MIMO de orden 3: u -> [theta; omega]
Ap = [0, 1, 0;
      -lc * g * m * cos(ThetaLin) / I, -B * r^2 / I, r * kuf / I;
      0, 0, -1 / tau_act];
Bp = [0; 0; 1 / tau_act];
Cp = [1, 0, 0;
      0, 1, 0];
Dp = [0; 0];
Gp = ss(Ap, Bp, Cp, Dp);

%% 3. Pesos W1, W2, W3 y sintesis MIMO directa (augw + hinfsyn)
% Escalamiento de unidades en velocidad (normalizacion MIMO para estabilizacion fuerte)
beta  = 0.15;
S_out = diag([1, beta]);
Gp_s  = S_out * Gp;

% W1: seguimiento en posicion (theta) y amortiguamiento en velocidad (omega)
M1 = 1.5; wb1 = 5.5; A1 = 1e-4;
W1_th = tf([1 / M1, wb1], [1, wb1 * A1]);
W1_w  = tf(0.25);
W1    = blkdiag(W1_th, W1_w);

% W2: acota esfuerzo de control KS (saturacion y ruido HF)
W2 = 5e-4 * tf([1 / 120, 1], [1 / 350, 1]);

% W3: robustez en alta frecuencia para T_theta y T_omega (corte antes del BMI160)
W3_th = tf([1 / 140, 0.05], [1 / 350, 1]);
W3_w  = tf([1 / 45,  0.02], [1 / 250, 1]);
W3    = blkdiag(W3_th, W3_w);

augmented = augw(Gp_s, W1, W2, W3);
[K_s, sys_CL, gam, info] = hinfsyn(augmented, 2, 1);
K_raw = K_s * S_out;

%% 4. Forma modal sin reduccion (x[0] = polo lento para anti-windup ESP32)
K_mod = canon(modalreal(K_raw), 'modal');
nMod  = order(K_mod);
is1x1 = arrayfun(@(k) norm(K_mod.A(k, [1:k-1, k+1:nMod])) < 1e-10 && ...
    norm(K_mod.A([1:k-1, k+1:nMod], k)) < 1e-10, 1:nMod);
diagAbs = abs(diag(K_mod.A)); diagAbs(~is1x1) = inf;
[~, idxSlow] = min(diagAbs);
perm = [idxSlow, setdiff(1:nMod, idxSlow, 'stable')];
K1 = ss(K_mod.A(perm, perm), K_mod.B(perm, :), K_mod.C(:, perm), K_mod.D);
K  = tf(K1);

%% 5. Exportacion a ESP32 y analisis de S, KS, T (posicion y velocidad)
K_discrete = exportar_Hinf_ESP32(K1, Ts, 'tustin');
[Ad, Bd, Cd, Dd] = ssdata(K_discrete);

S  = feedback(eye(2), Gp * K1);    % 2x2: S(1,1)=S_theta, S(2,2)=S_omega
KS = K1 * S;                       % 1x2: KS(1,1)=KS_theta, KS(1,2)=KS_omega
T  = feedback(Gp * K1, eye(2));    % 2x2: T(1,1)=T_theta, T(2,2)=T_omega
L  = minreal(K1 * Gp);             % 1x1 lazo abierto en la entrada de planta

am = allmargin(L);
fprintf('H-infinito MIMO (augw+hinfsyn, ThetaLin=%.0f deg) | gamma=%.4f | orden=%d\n', ...
    rad2deg(ThetaLin), gam, order(K1));
fprintf('Picos [dB] -> S_th=%.2f, S_w=%.2f | KS_th=%.2f, KS_w=%.2f | T_th=%.2f, T_w=%.2f\n', ...
    20*log10(norm(S(1,1), inf)), 20*log10(norm(S(2,2), inf)), ...
    20*log10(norm(KS(1,1), inf)), 20*log10(norm(KS(1,2), inf)), ...
    20*log10(norm(T(1,1), inf)), 20*log10(norm(T(2,2), inf)));
fprintf('Lazo abierto L(125 deg): PM=%.1f deg | GM=%.1f dB\n', ...
    min(am.PhaseMargin), 20*log10(min(am.GainMargin(am.GainMargin > 1))));

figure(1)
subplot(2, 3, 1), sigma(S(1,1), 1 / W1_th),  grid on, title('S_\theta vs 1/W_{1\theta}'), legend('S_\theta', '1/W_{1\theta}', 'Location', 'best')
subplot(2, 3, 2), sigma(KS(1,1), 1 / W2),    grid on, title('KS_\theta vs 1/W_2'),        legend('KS_\theta', '1/W_2', 'Location', 'best')
subplot(2, 3, 3), sigma(T(1,1), 1 / W3_th),  grid on, title('T_\theta vs 1/W_{3\theta}'), legend('T_\theta', '1/W_{3\theta}', 'Location', 'best')
subplot(2, 3, 4), sigma(S(2,2), 1 / W1_w),   grid on, title('S_\omega vs 1/W_{1\omega}'), legend('S_\omega', '1/W_{1\omega}', 'Location', 'best')
subplot(2, 3, 5), sigma(KS(1,2), beta / W2), grid on, title('KS_\omega vs \beta/W_2'),    legend('KS_\omega', '\beta/W_2', 'Location', 'best')
subplot(2, 3, 6), sigma(T(2,2), 1 / W3_w),   grid on, title('T_\omega vs 1/W_{3\omega}'), legend('T_\omega', '1/W_{3\omega}', 'Location', 'best')

figure(2)
subplot(2, 2, 1), sigma(S),      grid on, title('\sigma(S) MIMO')
subplot(2, 2, 2), sigma(T),      grid on, title('\sigma(T) MIMO')
subplot(2, 2, 3), step(T(1,1)),  grid on, title('Escalón \theta (r_\theta \rightarrow \theta)')
subplot(2, 2, 4), step(T(2,1)),  grid on, title('Velocidad \omega ante escalón \theta')

figure(3)
margin(L), grid on
