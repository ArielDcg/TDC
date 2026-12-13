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

%% ==========================================
%          MODELO LQI
% ==========================================

%% 1. Sistema aumentado

Aa = [Ass, zeros(2,1);
     -Css, 0];

Ba = [Bss;
      0];

Ea = [0;0;1];

%% 2. Controlabilidad

Co = ctrb(Aa,Ba);

assert(rank(Co)==3,...
    'El sistema aumentado no es controlable');

%% 3. Matrices de ponderacion

qi = 1000;

Qa = blkdiag(Q,qi);

Ra = R;

%% 4. Diseno LQI

[K_LQI,S_LQI,P_Riccati] = lqr(Aa,Ba,Qa,Ra);

Kx_LQI = K_LQI(1:2);
Ki_LQI = K_LQI(3);

K_LQI_col = K_LQI(:);

%% 5. Modelo de referencia

Am_LQI = Aa-Ba*K_LQI;

Bm_LQI = Ea;

Cm_LQI = eye(3);

Dm_LQI = zeros(3,1);

%% 6. Estabilidad

disp('Ganancias LQI:');
disp(K_LQI);

disp('Polos:');
disp(eig(Am_LQI));

%% 7. Punto de equilibrio

disp('PWM de equilibrio:');
disp(u0);

%% ==========================================
%             MRAC - LQI
% ==========================================

%% Matriz de Lyapunov

Qlyap_LQI = eye(3);

Plyap_LQI = lyap(Am_LQI',Qlyap_LQI);

disp('P de Lyapunov LQI:');
disp(Plyap_LQI);

disp('Autovalores de P:');
disp(eig(Plyap_LQI));

disp('Residuo de Lyapunov:');

disp(norm(Am_LQI'*Plyap_LQI + ...
    Plyap_LQI*Am_LQI + Qlyap_LQI,'fro'));

%% Tasas de adaptacion

GammaI = 1;

Gamma_LQI = diag([1000,300,GammaI]);

GammaScale = 0.2;

GammaA = GammaScale*Gamma_LQI;

xa0 = [0;0;0];
