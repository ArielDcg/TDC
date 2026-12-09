%% Reconstruccion OFFLINE de las leyes del MRAC con mediciones registradas.
% No es una prueba de lazo cerrado: las ganancias no actuaron sobre la planta.
% Guardar CSV sin los mensajes de arranque ni las lineas que comienzan por #.
clear; clc; close all;
T = readtable('registro.csv');
Ts = 0.005;
t = T.t_s;
assert(numel(t)>1 && all(abs(diff(t)-Ts)<1e-5), ...
    'El registro no es continuo a 5 ms. No integrar muestras faltantes.');
assert(all(isfinite(T{:,1:8}),'all'), 'Registro invalido');
theta0 = deg2rad(50);
x = [T.theta_rad-theta0, T.omega_rad_s];
rho = T.ref_rad-theta0;
e = [T.e1_rad,T.e2_rad_s];
% Valores del MRAC.m consultado en el repositorio; solo analisis numerico.
GammaX = diag([1000,300]);
GammaFiltro = 100000;
PB = [0.007224175;0.044847254];
K = zeros(height(T),3);
K(1,:) = [7.64657315,7.71898651,69.21205490];
for k=1:height(T)-1
    sigma = e(k,:)*PB;
    dK = [-GammaX*x(k,:).'*sigma; GammaFiltro*rho(k)*sigma];
    K(k+1,:) = K(k,:) + Ts*dK.';
end
figure;
subplot(3,1,1);
plot(t,rad2deg([T.ref_rad,T.theta_rad,T.theta_m_rad])); grid on;
legend('Referencia virtual','Medicion','Modelo'); ylabel('Angulo [deg]');
subplot(3,1,2);
plot(t,rad2deg(e)); grid on; legend('e1 [deg]','e2 [deg/s]');
subplot(3,1,3);
plot(t,K); grid on; legend('k1','k2','kf'); xlabel('Tiempo [s]');
title('Ganancias hipoteticas: sin realimentacion al actuador');
