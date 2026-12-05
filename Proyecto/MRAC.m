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
Bss = [0;r*kuf/I];
Css = [1,0];
Dss = [0];

planta = ss( Ass, Bss, Css, Dss);

Q = [100,0;0,10];

R = 0.1;

[Klqr,S,P] = lqr(planta,Q,R)

Kfiltro = -1/(Css*inv(Ass+Bss*Klqr)*Bss)

