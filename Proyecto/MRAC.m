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


%% =================================================
%         DISENO MRAC DIRECTO BASADO EN LQR
% ==================================================

%% 1. Modelo de referencia

Am = Ass - Bss*Klqr;
Bm = Bss*Kfiltro;

Cm = eye(2);
Dm = zeros(2,1);

ModeloReferencia = ss(Am,Bm,Cm,Dm);

%% 2. Ecuacion de Lyapunov

Qlyap = eye(2);

Plyap = lyap(Am',Qlyap);

disp('Matriz P de Lyapunov:');
disp(Plyap);

disp('Autovalores de P:');
disp(eig(Plyap));

disp('Residuo de Lyapunov:');
disp(norm(Am'*Plyap + Plyap*Am + Qlyap,'fro'));

%% 3. Tasas de adaptacion

GammaX = diag([1000,300]);

GammaFiltro = 100000;

%% 3.1 Modificacion Sigma

% Coeficientes de fuga adaptativa
sigmaX = 1e-4;

sigmaFiltro = 1e-6;

%% 4. Condiciones iniciales de las ganancias

Klqr0 = Klqr';

Kfiltro0 = Kfiltro;

K0 = [Klqr0;
      Kfiltro0];

%% 5. Punto de equilibrio

u0 = m*g*lc*sin(ThetaLin)/(r*Kuf);

%% 6. Condiciones iniciales

ThetaInicial = ThetaLin;
OmegaInicial = 0;

x0 = [ThetaInicial - ThetaLin;
      OmegaInicial];

xm0 = x0;

%% 7. Verificar condiciones de acoplamiento

RA = Am - (Ass - Bss*Klqr0');

RB = Bm - Bss*Kfiltro0;

disp('Residuo de acoplamiento A:');
disp(norm(RA,'fro'));

disp('Residuo de acoplamiento B:');
disp(norm(RB,2));

%% 8. Periodo de muestreo para estudio posterior

Ts = 0.002;



