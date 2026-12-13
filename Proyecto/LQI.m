%% Parametros del modelo (Simulink)

r = 135.0e-3; % radio al motor [m]
lc = 40.67e-3; % al centro de masa [m]
I = 3.2*382.232e-7; % inercia brazo [kg*m^2]
m = 30.00e-3; % masa  brazo [kg]
g = 9.81; % gravedad [m/s^2]
ThetaLin = deg2rad(50);
%========Frición Viscosa =========== 
%B = -c.b*I/r^2;

% B = 0.0041; %Ajustado para seguir envolvente[Estático]
 B = 6*0.0041; %Ajustado para mejor respuesta dinámica

%========Torque mínimo ==============[Experimentos]
Tc = 2.7425e-05;
mu_0 = 0.7; %Frición brazo-Eje experimental (ignorar)
%==============Kuf Lineal===============

% kuf = fit_linear(1);
% kuf_0 = fit_linear(2);

Kuf = 9.2568e-04;
kuf_0 = 9.2568e-04;

Ass = [0 , 1; -lc*g*m*cosd(50)/I , -B*r^2/I];
Bss = [0;r*Kuf/I];
Css = [1,0];
Dss = [0];

planta = ss( Ass, Bss, Css, Dss);

Q = [100,0;0,10];

R = 0.1;

[Klqr,S,P] = lqr(planta,Q,R)

Kfiltro = -1/(Css*inv(Ass-Bss*Klqr)*Bss)

u0 = m*g*lc*sin(ThetaLin)/(r*Kuf);

%% ================================================
%       DISEÑO LQR CON ACCION INTEGRAL (LQI)
% ================================================

%% 1. Modelo aumentado

A = Ass;
B = Bss;
C = Css;

n = size(A,1);
p = size(C,1);

% Matriz del sistema aumentado
Aa = [A, zeros(n,p);
     -C, zeros(p,p)];

% Matriz de entrada de control
Ba = [B;
      zeros(p,size(B,2))];

% Matriz de entrada de referencia
Ea = [zeros(n,p);
      eye(p)];

disp('Matriz Aa:');
disp(Aa);

disp('Matriz Ba:');
disp(Ba);

disp('Matriz Ea:');
disp(Ea);

%% 2. Verificacion de controlabilidad

Co = ctrb(Aa,Ba);

rango = rank(Co);

disp('Rango de controlabilidad:');
disp(rango);

if rango == size(Aa,1)
    disp('Sistema aumentado completamente controlable');
else
    error('El sistema aumentado no es completamente controlable');
end

%% 3. Matrices de ponderacion

qi = 100;

Qa = blkdiag(Q,qi);

Ra = R;

disp('Matriz Qa:');
disp(Qa);

%% 4. Diseno LQR aumentado

[K_LQI,S_LQI,P_LQI] = lqr(Aa,Ba,Qa,Ra);

% Separar ganancias
Kx_LQI = K_LQI(1:2);

Ki_LQI = K_LQI(3);

disp('Ganancias LQI:');

disp('Kx:');
disp(Kx_LQI);

disp('Ki:');
disp(Ki_LQI);

%% 5. Verificar estabilidad

Acl = Aa-Ba*K_LQI;

polos_LQI = eig(Acl);

disp('Polos del sistema realimentado:');
disp(polos_LQI);

%% 6. Simulacion LQI

TsSim = 0.002;

t = (0:TsSim:20)';

% Condiciones iniciales
ThetaInicial = deg2rad(43);
OmegaInicial = 0;

% Condicion inicial del integrador
xi0 = 0;

x0 = [ThetaInicial-ThetaLin;
      OmegaInicial];

xa0 = [x0;xi0];

% Referencia
ThetaReferencia = deg2rad(60);

rho = ThetaReferencia-ThetaLin;

rhoVec = rho*ones(size(t));

%% Sistema realimentado

sysLQI = ss(Acl,Ea,eye(3),zeros(3,1));

% Simulacion
[xa,tout] = lsim(sysLQI,rhoVec,t,xa0);

% Recuperar estados
x1 = xa(:,1);
x2 = xa(:,2);
xi = xa(:,3);

% Angulo absoluto
ThetaLQI = rad2deg(ThetaLin+x1);

% Velocidad
OmegaLQI = rad2deg(x2);

% Control
uDelta = -xa*K_LQI';

uPWM = u0+uDelta;

%% Graficas

figure;

subplot(3,1,1);

plot(tout,ThetaLQI,'LineWidth',1.5);
hold on;

yline(50,'--r','Referencia');

grid on;
ylabel('Angulo [deg]');
title('Seguimiento LQI');

subplot(3,1,2);

plot(tout,OmegaLQI,'LineWidth',1.5);

grid on;
ylabel('Velocidad [deg/s]');

subplot(3,1,3);

plot(tout,uPWM,'LineWidth',1.5);
hold on;

yline(100,'--r','PWM maximo');
yline(0,'--r');

grid on;
ylabel('PWM [%]');
xlabel('Tiempo [s]');
title('Accion de control');

%% 7. Rechazo de perturbacion constante

dPWM = 2;

% Entrada:
% Primera columna: referencia
% Segunda columna: perturbacion equivalente en PWM

U = [rhoVec, dPWM*ones(size(t))];

% Modelo aumentado con perturbacion
sysPert = ss(Acl,[Ea Ba],eye(3),zeros(3,2));

xaPert = lsim(sysPert,U,t,xa0);

ThetaPert = rad2deg(ThetaLin+xaPert(:,1));

figure;

plot(tout,ThetaLQI,'b','LineWidth',1.5);
hold on;

plot(tout,ThetaPert,'r','LineWidth',1.5);

yline(50,'--k','Referencia');

grid on;

xlabel('Tiempo [s]');
ylabel('Angulo [deg]');

legend('Sin perturbacion','Con perturbacion');

title('Rechazo de perturbacion con LQI');