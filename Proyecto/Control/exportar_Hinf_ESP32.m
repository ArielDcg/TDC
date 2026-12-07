function Kd = exportar_Hinf_ESP32(K, Ts, metodo, rutaHeader)
% EXPORTAR_HINF_ESP32  Discretiza un controlador H-infinito y genera Hinf_coefs.h.
% Uso:
%   Kd = exportar_Hinf_ESP32(K)
%   Kd = exportar_Hinf_ESP32(K, Ts, metodo)
%   Kd = exportar_Hinf_ESP32(K, Ts, metodo, rutaHeader) % '' para no escribir archivo

if nargin < 2 || isempty(Ts),     Ts = 0.005; end
if nargin < 3 || isempty(metodo), metodo = 'tustin'; end
if nargin < 4
    baseDir = fileparts(mfilename('fullpath'));
    rutaHeader = fullfile(baseDir, ['C', char(243), 'digo_proyecto'], 'include', 'Hinf_coefs.h');
end

K_ss = ss(K);
[ny, nu] = size(K_ss);
assert(ny == 1 && (nu == 1 || nu == 2), 'K debe tener 1 salida y 1 o 2 entradas.');

if K_ss.Ts == 0
    Kd = c2d(K_ss, Ts, metodo);
else
    Kd = K_ss;
    Ts = Kd.Ts;
    metodo = 'discreto';
end

[Ad, Bd, Cd, Dd] = ssdata(Kd);
N = size(Ad, 1);
polosD = eig(Ad);

fprintf('H-infinito ESP32 | N = %d | nu = %d | Ts = %.3f ms | %s\n', N, nu, Ts * 1000, metodo);
disp('Polos discretos:'); disp(polosD.');
if any(abs(polosD) > 1 + 1e-6)
    warning('El controlador discreto tiene polos inestables (|z| > 1).');
end

if isempty(rutaHeader)
    return;
end

fid = fopen(rutaHeader, 'w');
assert(fid >= 0, 'No se pudo abrir %s para escritura.', rutaHeader);
cleanupObj = onCleanup(@() fclose(fid));

fprintf(fid, '// Coeficientes del controlador H-infinito discreto (generados por exportar_Hinf_ESP32.m)\n');
fprintf(fid, '// Orden N = %d | nu = %d | %s Ts = %.3f ms\n', N, nu, metodo, Ts * 1000);
fprintf(fid, '#pragma once\n\n#include <cstdint>\n\n');
fprintf(fid, 'constexpr int HINF_N = %d;\n', N);
fprintf(fid, 'constexpr int HINF_NU = %d;\n', nu);
fprintf(fid, 'constexpr double HINF_TS_S = %.12e;\n', Ts);
fprintf(fid, 'constexpr uint32_t HINF_TS_US = %dUL;\n\n', round(Ts * 1e6));

fprintf(fid, 'constexpr double HINF_AD[HINF_N][HINF_N] = {\n');
for i = 1:N
    sep = ','; if i == N, sep = ''; end
    fprintf(fid, '    {%s}%s\n', strjoin(arrayfun(@(v) sprintf('%.12e', v), Ad(i, :), 'UniformOutput', false), ', '), sep);
end
fprintf(fid, '};\n\n');

fprintf(fid, 'constexpr double HINF_BD[HINF_N][HINF_NU] = {\n');
for i = 1:N
    sep = ','; if i == N, sep = ''; end
    fprintf(fid, '    {%s}%s\n', strjoin(arrayfun(@(v) sprintf('%.12e', v), Bd(i, :), 'UniformOutput', false), ', '), sep);
end
fprintf(fid, '};\n\n');

fprintf(fid, 'constexpr double HINF_CD[HINF_N] = {%s};\n', ...
    strjoin(arrayfun(@(v) sprintf('%.12e', v), Cd(1, :), 'UniformOutput', false), ', '));
fprintf(fid, 'constexpr double HINF_DD[HINF_NU] = {%s};\n', ...
    strjoin(arrayfun(@(v) sprintf('%.12e', v), Dd(1, :), 'UniformOutput', false), ', '));

fprintf('Actualizado: %s\n', rutaHeader);
end
