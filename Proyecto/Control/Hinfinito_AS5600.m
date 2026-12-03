%% Diseno de Controlador H-infinito SISO (Solo Encoder AS5600)
% Planta: Aeropendulo linealizado alrededor de ThetaLin = 50 deg.
% Sensor utilizado: unicamente medicion angular theta del AS5600 (nmeas = 1).
% No utiliza el giroscopo del BMI160 (sin canal derivativo G*s).
%
% Formulacion H-infinito de 4 bloques (S, KS, T, GS):
%   - Evita la cancelacion de los polos resonantes subamortiguados de G(s).
%   - Garantiza estabilidad robusta frente a la variacion gravitacional
%     Delta_k(theta*) = m*g*lc*(cos(theta*) - cos(50 deg)) / (r*kuf)
%     en todo el recorrido [0, 172] deg e incertidumbres parametricas.
%   - Supera en margen de estabilidad robusta (robstab) y atenuacion de
%     ruido en alta frecuencia (||KS||_inf) al PI+D Equilibrado-172 y al PIDF.

clearvars; clc; close all;

%% 1. Parametros de la planta y modelo SISO linealizado (theta* = 50 deg)
r = 135.0e-3;            % Radio al motor [m]
lc = 40.67e-3;           % Distancia al centro de masa [m]
I = 3.2 * 382.232e-7;    % Inercia del brazo [kg*m^2]
m = 30.00e-3;            % Masa del brazo [kg]
g = 9.81;                % Gravedad [m/s^2]
ThetaLin = deg2rad(50);  % Punto de operacion nominal [rad]

B = 6 * 0.0041;          % Friccion viscosa ajustada [N*s/m]
kuf = 9.2568e-04;        % Ganancia lineal PWM -> fuerza [N/%PWM]
Ts = 0.005;              % Periodo de muestreo discreto [s] (5 ms / 200 Hz)

s = tf('s');
z = tf('z', Ts);

% Planta SISO nominal: entrada u [% PWM] -> salida theta [rad] (AS5600)
G0 = kuf * (r / I) / (s^2 + s * (B * r^2) / I + (lc * g * m * cos(ThetaLin)) / I);
G = ss(G0);

fprintf('=== Planta SISO Nominal (theta* = 50 deg, solo AS5600) ===\n');
fprintf('DC gain G(0) = %.6f rad/%%PWM (esfuerzo estatico 1/G(0) = %.2f %%PWM/rad)\n', ...
    dcgain(G0), 1 / dcgain(G0));

%% 2. Pesos H-infinito (4 bloques) y sintesis hinfsyn
% W1(s): Sensibilidad S -> seguimiento, rechazo a perturbaciones y accion cuasi-integral
M1 = 1.48;               % Cota maxima de sensibilidad Ms
wb1 = 6.0;               % Ancho de banda minimo deseado [rad/s]
A1 = 1e-4;               % Atenuacion en DC (< 0.01% error estacionario)
W1 = tf([1 / M1, wb1], [1, wb1 * A1]);

% Wdu(s): Perturbacion de par a la entrada -> acota ||G*S||_inf <= gamma / kd
% Se acopla a wb1 para evitar la cancelacion polo-cero de la resonancia de G(s)
% y asegurar estabilidad en [0, 172] deg (|Delta_k|_max = 156.4 %%PWM/rad).
kd = 220;
Wdu = kd * tf([1, 0], [1, wb1]);

% W2(s): Esfuerzo de control KS -> limita amplificacion de ruido del AS5600 (< 1500)
W2 = tf(1 / 1500);

% W3(s): Sensibilidad complementaria T -> incertidumbre de alta frecuencia
% (retardo ZOH/I2C de 5 ms y dinamica no modelada motor-helice), fuerza K_full(inf) = 0
W3 = tf([1 / 360, 0.15], [1 / 3000, 1]);

% Construccion de la planta generalizada P (nmeas = 1, ncont = 1)
G.u = 'u_p';
G.y = 'y';
Wdu_ss = ss(Wdu); Wdu_ss.u = 'du'; Wdu_ss.y = 'd_in';
sum_u = sumblk('u_p = u + d_in');
sum_e = sumblk('e = r - y');
W1_ss = ss(W1); W1_ss.u = 'e'; W1_ss.y = 'z1';
W2_ss = ss(W2); W2_ss.u = 'u'; W2_ss.y = 'z2';
W3_ss = ss(W3); W3_ss.u = 'y'; W3_ss.y = 'z3';

P = connect(G, Wdu_ss, sum_u, sum_e, W1_ss, W2_ss, W3_ss, ...
    {'r', 'du', 'u'}, {'z1', 'z2', 'z3', 'e'});

nmeas = 1;
ncont = 1;
[K_full, sys_CL, gam, info] = hinfsyn(P, nmeas, ncont);

fprintf('\n=== Sintesis H-infinito SISO (4 bloques) ===\n');
fprintf('gamma = %.4f (cota alcanzada < 1.0: %s), orden K_full = %d\n', ...
    gam, string(gam < 1.0), order(K_full));

%% 3. Reduccion de orden libre de ringing y discretizacion (Ts = 5 ms)
% 1) Residualizar modos parasitos muy rapidos (> 300 rad/s) antes de Tustin
%    para evitar polos discretos en el semieje real negativo (ringing en PWM).
Km = modalreal(K_full);
fastModes = abs(eig(Km.A)) > 300;
K_red3 = modred(Km, fastModes, 'MatchDC');

% 2) Reduccion balanceada a orden 2 (mismo orden que PIDF / Hinf_coefs.h)
optsRed = balredOptions('StateElimMethod', 'MatchDC');
K_red2 = balred(K_red3, 2, optsRed);

% Controlador continuo seleccionado (orden 2)
K_cont = K_red2;
K_tf = zpk(tf(K_cont));

% Discretizacion por Tustin a Ts = 5 ms
K_discrete = c2d(ss(K_cont), Ts, 'tustin');
[Ad, Bd, Cd, Dd] = ssdata(K_discrete);
[NumKH, DenKH] = tfdata(tf(K_cont), 'v');
[NumKD, DenKD] = tfdata(tf(K_discrete), 'v');

% Prefiltro de referencia opcional (2-GDL) para comparar escalon frente al PI+D
Fr = tf(1, [1 / 8, 1]);

fprintf('\n=== Controlador Reducido y Discretizado (Ts = %.1f ms) ===\n', Ts * 1000);
fprintf('Orden: K_full=%d -> K_red3=%d -> K_red2=%d\n', ...
    order(K_full), order(K_red3), order(K_cont));
disp('Funcion de transferencia K_cont(s) [ZPK]:');
disp(K_tf);
fprintf('Polos discretos de K_discrete(z): ');
fprintf('%.6f  ', pole(K_discrete));
fprintf('\n');

%% 4. Validacion de robustez y comparacion directa vs PI+D y PIDF
% Controladores de referencia del repositorio:
%   1) PI+D Equilibrado-172 (Control/Codigo_proyecto/src/PI+D.cpp)
C1_pid = 100 + 140 / s;
C2_pid = 14 * 100 * s / (s + 100);
K_pid_d_loop = C1_pid + C2_pid;

%   Discretizacion exacta implementada en PI+D.cpp (Euler adelante I, Backward Euler D)
C1d_pid = 100 + 140 * Ts / (z - 1);
C2d_pid = (14 * 100 / (1 + 100 * Ts)) * (z - 1) / (z - 1 / (1 + 100 * Ts));
Kd_pid_d = C1d_pid + C2d_pid;

%   2) PIDF del Informe (Seccion 5: Kp = 85.4038, Ki = 179.7975, Kd = 7.853, N = 40)
K_pidf = 85.4038 + 179.7975 / s + 7.853 * 40 * s / (s + 40);
Kd_pidf = 85.4038 + 179.7975 * Ts / (z - 1) + ...
    (7.853 * 40 / (1 + 40 * Ts)) * (z - 1) / (z - 1 / (1 + 40 * Ts));

Kd_hinf2 = tf(K_discrete);
Kd_hinf3 = c2d(K_red3, Ts, 'tustin');

% 4.1 Metricas nominales en tiempo continuo (theta* = 50 deg)
fprintf('\n=== Comparacion Nominal Continuo (theta* = 50 deg) ===\n');
fprintf('%-16s | %7s | %7s | %6s | %6s | %6s | %7s | %8s | %6s\n', ...
    'Controlador', 'GM [dB]', 'PM[deg]', 'Wcp', 'Ms', 'Mt', '||KS||', 'Max|Dk|', 'Disk');
fprintf('%s\n', repmat('-', 1, 90));

ctrlContList = {
    'Hinf_AS5600_o2', K_cont;
    'Hinf_AS5600_o3', K_red3;
    'Hinf_AS5600_o5', K_full;
    'PI+D_Eq172',     K_pid_d_loop;
    'PIDF_Informe',   K_pidf
};

for idx = 1:size(ctrlContList, 1)
    nombre = ctrlContList{idx, 1};
    Kc = ctrlContList{idx, 2};
    Lc = Kc * G0;
    [Gm, Pm, ~, Wcp] = margin(Lc);
    dm = diskmargin(Lc);
    Ms = getPeakGain(feedback(1, Lc));
    Mt = getPeakGain(feedback(Lc, 1));
    KSinf = getPeakGain(feedback(Kc, G0));
    GSinf = getPeakGain(G0 * feedback(1, Lc));
    fprintf('%-16s | %7.2f | %7.2f | %6.2f | %6.3f | %6.3f | %7.1f | %8.1f | %6.3f\n', ...
        nombre, 20 * log10(Gm), Pm, Wcp, Ms, Mt, KSinf, 1 / GSinf, dm.DiskMargin);
end

% 4.2 Estabilidad robusta parametrica certificada (robstab)
% Incertidumbre simultanea: I +-25%, B +-40%, kuf +-20%, cos(theta*) en [cos(172), cos(0)]
Iu = ureal('I', I, 'Percentage', 25);
Bu = ureal('B', B, 'Percentage', 40);
kufu = ureal('kuf', kuf, 'Percentage', 20);
cosTh = ureal('cosTh', cosd(50), 'Range', [cosd(172), cosd(0)]);
Gu = kufu * (r / Iu) / (s^2 + s * (Bu * r^2) / Iu + (lc * g * m * cosTh) / Iu);

sm_hinf2 = robstab(feedback(K_cont * Gu, 1));
sm_hinf3 = robstab(feedback(K_red3 * Gu, 1));
sm_pid   = robstab(feedback(K_pid_d_loop * Gu, 1));
sm_pidf  = robstab(feedback(K_pidf * Gu, 1));

fprintf('\n=== Estabilidad Robusta Parametrica (robstab: I+-25%%, B+-40%%, kuf+-20%%, theta* in [0,172] deg) ===\n');
fprintf('  Hinf_AS5600 (orden 2): LowerBound = %.3f | UpperBound = %.3f\n', sm_hinf2.LowerBound, sm_hinf2.UpperBound);
fprintf('  Hinf_AS5600 (orden 3): LowerBound = %.3f | UpperBound = %.3f\n', sm_hinf3.LowerBound, sm_hinf3.UpperBound);
fprintf('  PI+D Equilibrado-172 : LowerBound = %.3f | UpperBound = %.3f\n', sm_pid.LowerBound, sm_pid.UpperBound);
fprintf('  PIDF del Informe     : LowerBound = %.3f | UpperBound = %.3f\n', sm_pidf.LowerBound, sm_pidf.UpperBound);

% 4.3 Barrido discreto (ZOH Ts = 5 ms + 1 muestra de retardo z^-1) en todo el recorrido
angulos = [10, 50, 90, 130, 165, 172];
ctrlDiscList = {
    'Hinf_AS5600_o2', Kd_hinf2;
    'Hinf_AS5600_o3', Kd_hinf3;
    'PI+D_Eq172',     Kd_pid_d;
    'PIDF_Informe',   Kd_pidf
};

fprintf('\n=== Barrido Discreto (Ts = %.1f ms, ZOH + 1 muestra de retardo) ===\n', Ts * 1000);
for idx = 1:size(ctrlDiscList, 1)
    nombre = ctrlDiscList{idx, 1};
    Kd = ctrlDiscList{idx, 2};
    fprintf('--- %s ---\n', nombre);
    for ang = angulos
        Ga = kuf * (r / I) / (s^2 + s * (B * r^2) / I + (lc * g * m * cosd(ang)) / I);
        Gad = c2d(Ga, Ts, 'zoh') * z^(-1);
        Ld = Kd * Gad;
        cl_d = feedback(Ld, 1);
        stab = isstable(cl_d);
        if stab
            [Gm, Pm, ~, Wcp] = margin(Ld);
            dm = diskmargin(Ld);
            Ms = getPeakGain(feedback(1, Ld));
            KSinf = getPeakGain(feedback(Kd, Gad));
            fprintf('  theta=%3d deg: ESTABLE  | GM=%6.2f dB | PM=%6.2f deg | Wcp=%5.2f | Ms=%6.3f | ||KS||=%6.1f | Disk=%.3f\n', ...
                ang, 20 * log10(Gm), Pm, Wcp, Ms, KSinf, dm.DiskMargin);
        else
            maxP = max(abs(pole(cl_d)));
            fprintf('  theta=%3d deg: INESTABLE (max|z| = %.5f)\n', ang, maxP);
        end
    end
end

%% 5. Graficas de diagnostico y comparacion
w = logspace(-2, 3.2, 600);

S_h  = feedback(1, K_cont * G0);
KS_h = feedback(K_cont, G0);
T_h  = feedback(K_cont * G0, 1);
GS_h = G0 * S_h;

S_p  = feedback(1, K_pid_d_loop * G0);
KS_p = feedback(K_pid_d_loop, G0);
T_p  = feedback(K_pid_d_loop * G0, 1);
GS_p = G0 * S_p;

% Figura 1: Verificacion de especificaciones H-infinito frente a pesos
figure(1);
subplot(2, 2, 1);
bodemag(S_h, 1 / W1, w); grid on;
title('Sensibilidad S vs 1/W_1');
legend('S (H_\infty)', '1/W_1', 'Location', 'best');

subplot(2, 2, 2);
bodemag(KS_h, 1 / W2, w); grid on;
title('Esfuerzo / Ruido KS vs 1/W_2');
legend('KS (H_\infty)', '1/W_2', 'Location', 'best');

subplot(2, 2, 3);
bodemag(T_h, 1 / W3, w); grid on;
title('Sensibilidad Complementaria T vs 1/W_3');
legend('T (H_\infty)', '1/W_3', 'Location', 'best');

subplot(2, 2, 4);
bodemag(GS_h, 1 / (W1 * Wdu), w); grid on;
title('Rechazo de Par GS vs 1/(W_1 W_{du})');
legend('GS (H_\infty)', 'Cota 1/(W_1 W_{du})', 'Location', 'best');

% Figura 2: Comparacion directa H-infinito (solo AS5600) vs PI+D Equilibrado-172
figure(2);
subplot(2, 2, 1);
bodemag(S_h, S_p, w); grid on;
title('Sensibilidad S(j\omega): H_\infty vs PI+D');
legend('H_\infty (solo AS5600)', 'PI+D Eq-172', 'Location', 'best');

subplot(2, 2, 2);
bodemag(KS_h, KS_p, w); grid on;
title('Amplificacion de Ruido KS(j\omega)');
legend('H_\infty (solo AS5600)', 'PI+D Eq-172', 'Location', 'best');

subplot(2, 2, 3);
bodemag(GS_h, GS_p, w); grid on;
title('Rechazo a Perturbacion de Carga GS(j\omega)');
legend('H_\infty (solo AS5600)', 'PI+D Eq-172', 'Location', 'best');

subplot(2, 2, 4);
t = 0:Ts:3.0;
G165_d = c2d(kuf * (r / I) / (s^2 + s * (B * r^2) / I + (lc * g * m * cosd(165)) / I), Ts, 'zoh') * z^(-1);
G50_d  = c2d(G0, Ts, 'zoh') * z^(-1);
T_h_50_2dof  = c2d(Fr, Ts, 'tustin') * feedback(Kd_hinf2 * G50_d, 1);
T_p_50       = feedback(c2d(C1_pid, Ts, 'tustin') * G50_d, 1 + c2d(C2_pid, Ts, 'tustin') * G50_d);
T_h_165_2dof = c2d(Fr, Ts, 'tustin') * feedback(Kd_hinf2 * G165_d, 1);
T_p_165      = c2d(C1_pid, Ts, 'tustin') * G165_d / (1 + (C1d_pid + C2d_pid) * G165_d);
step(T_h_50_2dof, T_p_50, T_h_165_2dof, T_p_165, t); grid on;
title('Escalon Discreto (50^\circ vs 165^\circ)');
legend('H_\infty (50^\circ)', 'PI+D (50^\circ)', 'H_\infty (165^\circ)', 'PI+D (165^\circ)', 'Location', 'best');

% Figura 3: Margenes de estabilidad en lazo abierto
figure(3);
margin(K_cont * G0);
grid on;
title('Diagrama de Bode y Margenes: L(s) = K_{H_\infty}(s) G_{50}(s)');
