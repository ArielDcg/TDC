function Kd = exportar_Hinf_ESP32(K, Ts, metodo, uffGain, tauFf, rutaHeader)
% EXPORTAR_HINF_ESP32  Discretiza un controlador H-infinito y genera Hinf_coefs.h
% para la ESP32, adaptado del flujo de C_Hinf.m del profesor.
%
% Uso:
%   Kd = exportar_Hinf_ESP32(K)
%   Kd = exportar_Hinf_ESP32(K, Ts)
%   Kd = exportar_Hinf_ESP32(K, Ts, metodo)
%   Kd = exportar_Hinf_ESP32(K, Ts, metodo, uffGain, tauFf)
%   Kd = exportar_Hinf_ESP32(K, Ts, metodo, uffGain, tauFf, rutaHeader)
%
% Entradas:
%   K          - Controlador LTI (ss, tf o zpk), continuo o ya discreto.
%                1 salida (% PWM) y 1 entrada (AS5600) o 2 entradas (AS5600 + BMI160).
%   Ts         - Periodo de muestreo [s] (por defecto 0.005 s = 5 ms / 200 Hz).
%   metodo     - Metodo para c2d: 'zoh' (por defecto, igual que C_Hinf.m) o 'tustin'.
%   uffGain    - Ganancia del feedforward por LUT experimental:
%                  0.0 (por defecto) -> ley pura del profesor: u = C*x + D*e
%                  1.0               -> suma tabla de equilibrio u_ff (util si K no tiene integrador)
%   tauFf      - Constante de tiempo [s] del filtro de 1er orden de la LUT (por defecto 0.0).
%   rutaHeader - Ruta destino del archivo .h. Por defecto sobrescribe
%                Control/Código_proyecto/include/Hinf_coefs.h.
%                Pasar '' (cadena vacia) para solo imprimir matrices en consola sin escribir archivo.
%
% Salida:
%   Kd         - Controlador discreto en espacio de estados (ss).

if nargin < 2 || isempty(Ts),     Ts = 0.005; end
if nargin < 3 || isempty(metodo), metodo = 'zoh'; end
if nargin < 4 || isempty(uffGain), uffGain = 0.0; end
if nargin < 5 || isempty(tauFf),  tauFf = 0.0; end
if nargin < 6
    baseDir = fileparts(mfilename('fullpath'));
    rutaHeader = fullfile(baseDir, ['C', char(243), 'digo_proyecto'], 'include', 'Hinf_coefs.h');
end

K_ss = ss(K);
[ny, nu] = size(K_ss);
if ny ~= 1
    error('El controlador K debe tener exactamente 1 salida (PWM %%). Se recibieron %d.', ny);
end
if nu ~= 1 && nu ~= 2
    error('El controlador K debe tener 1 entrada (AS5600) o 2 entradas (AS5600 + BMI160). Se recibieron %d.', nu);
end

% Discretizacion (igual que Kd = c2d(K1, Ts) en C_Hinf.m)
if K_ss.Ts == 0
    Kd = c2d(K_ss, Ts, metodo);
    metodoDesc = metodo;
else
    Kd = K_ss;
    Ts = Kd.Ts;
    metodoDesc = 'ya_discreto';
end

[Ad, Bd, Cd, Dd] = ssdata(Kd);
N = size(Ad, 1);
tsUs = round(Ts * 1e6);

% Diagnostico de polos discretos
polosD = eig(Ad);
fprintf('\n=== Exportacion H-infinito para ESP32 ===\n');
fprintf('Orden N = %d | Entradas nu = %d (%s) | Ts = %.3f ms (%d us) | Metodo = %s | FF = %.2f\n', ...
    N, nu, ternary(nu == 1, 'solo AS5600', 'AS5600 + BMI160'), Ts * 1000, tsUs, metodoDesc, uffGain);
fprintf('Polos discretos eig(Ad): ');
for k = 1:numel(polosD)
    if abs(imag(polosD(k))) < 1e-12
        fprintf('%.6f  ', real(polosD(k)));
    else
        fprintf('%.6f%+.6fi  ', real(polosD(k)), imag(polosD(k)));
    end
end
fprintf('\n');

if any(abs(polosD) > 1 + 1e-6)
    warning('El controlador discreto tiene polos inestables (|z| > 1). Revisa Ts o el diseno.');
end
if any(real(polosD) < -0.05 & abs(imag(polosD)) < 1e-6)
    warning('Hay polos reales negativos en z (posible ringing en PWM). Prueba ZOH o residualiza modos > 2/Ts antes de Tustin.');
end

% Impresion en consola estilo C_Hinf.m del profesor
fprintf('\n--- Matrices Controlador Discreto (formato C) ---\n');
for i = 1:N
    for j = 1:N
        fprintf('A[%d][%d] = %.12e;\n', i - 1, j - 1, Ad(i, j));
    end
end
for i = 1:N
    for j = 1:nu
        fprintf('B[%d][%d] = %.12e;\n', i - 1, j - 1, Bd(i, j));
    end
end
for i = 1:N
    fprintf('C[0][%d] = %.12e;\n', i - 1, Cd(1, i));
end
for j = 1:nu
    fprintf('D[0][%d] = %.12e;\n', j - 1, Dd(1, j));
end

if isempty(rutaHeader)
    fprintf('Modo solo consulta: no se escribio ningun archivo .h.\n');
    return;
end

% Tabla experimental de equilibrio (CaracterizacionKuf)
uffAngDeg = [8.173500000000e+00, 1.183860000000e+01, 1.491510000000e+01, ...
             1.852690000000e+01, 2.143670000000e+01, 2.426630000000e+01, ...
             2.724550000000e+01, 3.010250000000e+01, 3.282700000000e+01, ...
             3.537550000000e+01, 3.799490000000e+01, 4.092160000000e+01, ...
             4.372550000000e+01, 4.705670000000e+01, 5.008870000000e+01, ...
             5.341990000000e+01, 5.602120000000e+01, 5.909760000000e+01, ...
             6.397484545455e+01, 6.901769393939e+01, 7.669129880952e+01];
uffPwm    = [1.000000000000e+01, 1.400000000000e+01, 1.800000000000e+01, ...
             2.200000000000e+01, 2.600000000000e+01, 3.000000000000e+01, ...
             3.400000000000e+01, 3.800000000000e+01, 4.200000000000e+01, ...
             4.600000000000e+01, 5.000000000000e+01, 5.400000000000e+01, ...
             5.800000000000e+01, 6.200000000000e+01, 6.600000000000e+01, ...
             7.000000000000e+01, 7.400000000000e+01, 7.800000000000e+01, ...
             8.200000000000e+01, 8.600000000000e+01, 9.000000000000e+01];

fid = fopen(rutaHeader, 'w');
if fid < 0
    error('No se pudo abrir para escritura: %s', rutaHeader);
end
cleanupObj = onCleanup(@() fclose(fid));

fprintf(fid, '// Coeficientes del controlador H-infinito discreto generados por exportar_Hinf_ESP32.m\n');
fprintf(fid, '// Orden N = %d | Entradas nu = %d (%s) | Discretizacion: %s | Ts = %.3f ms\n', ...
    N, nu, ternary(nu == 1, 'solo AS5600', 'AS5600 + BMI160'), metodoDesc, Ts * 1000);
fprintf(fid, '#pragma once\n\n');
fprintf(fid, '#include <cstdint>\n\n');

fprintf(fid, 'constexpr int HINF_N = %d;\n', N);
fprintf(fid, 'constexpr int HINF_NU = %d;\n', nu);
fprintf(fid, 'constexpr double HINF_TS_S = %.12e;\n', Ts);
fprintf(fid, 'constexpr uint32_t HINF_TS_US = %dUL;\n\n', tsUs);

fprintf(fid, '// Feedforward opcional por tabla experimental (0.0 = ley pura u = C*x + D*e)\n');
fprintf(fid, 'constexpr double HINF_UFF_GAIN = %.12e;\n', uffGain);
fprintf(fid, 'constexpr double HINF_TAU_FF_S = %.12e;\n\n', tauFf);

fprintf(fid, 'constexpr double HINF_AD[HINF_N][HINF_N] = {\n');
for i = 1:N
    fprintf(fid, '    {%s}%s\n', joinNumbers(Ad(i, :)), ternary(i < N, ',', ''));
end
fprintf(fid, '};\n\n');

fprintf(fid, 'constexpr double HINF_BD[HINF_N][HINF_NU] = {\n');
for i = 1:N
    fprintf(fid, '    {%s}%s\n', joinNumbers(Bd(i, :)), ternary(i < N, ',', ''));
end
fprintf(fid, '};\n\n');

fprintf(fid, 'constexpr double HINF_CD[HINF_N] = {%s};\n', joinNumbers(Cd(1, :)));
fprintf(fid, 'constexpr double HINF_DD[HINF_NU] = {%s};\n\n', joinNumbers(Dd(1, :)));

fprintf(fid, 'constexpr int UFF_N = %d;\n', numel(uffAngDeg));
fprintf(fid, 'constexpr double UFF_ANG_DEG[UFF_N] = {%s};\n', joinNumbers(uffAngDeg));
fprintf(fid, 'constexpr double UFF_PWM[UFF_N] = {%s};\n', joinNumbers(uffPwm));

fprintf('\nArchivo actualizado correctamente:\n  %s\n', rutaHeader);
fprintf('Listo para compilar y cargar en la ESP32 con PlatformIO.\n');
end

function txt = joinNumbers(vec)
parts = arrayfun(@(v) sprintf('%.12e', v), vec, 'UniformOutput', false);
txt = strjoin(parts, ', ');
end

function out = ternary(cond, a, b)
if cond
    out = a;
else
    out = b;
end
end
