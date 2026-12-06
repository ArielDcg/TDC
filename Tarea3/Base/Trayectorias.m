
x0 = 0;      y0 = 0;      %Puntos 
x1 = 0.5;   y1 = pi/6;      

  xd0 = 0;    dy0 = 0;    
xd1 = 0.5;    dy1 = 0;    

  xdd0 = 0;  ddy0 = 0;
xdd1 = 0.5;  ddy1 = 0;  


A_Sys = [      x0^5,      x0^4,      x0^3,   x0^2, x0,  1;      %%Sistema 6x6
           x1^5,      x1^4,      x1^3,   x1^2, x1,  1;
        5*xd0^4,   4*xd0^3,   3*xd0^2,  2*xd0,  1,  0;
        5*xd1^4,   4*xd1^3,   3*xd1^2,  2*xd1,  1,  0;
      20*xdd0^3, 12*xdd0^2,  6*xdd0^1,      2,  0,  0;
      20*xdd1^3, 12*xdd1^2,  6*xdd1^1,      2,  0,  0];

b_Sys = [y0; y1; dy0; dy1; ddy0; ddy1]; %Vector de f(x) correspondiente

p = linsolve(A_Sys,b_Sys); %Vector de coeficientes solución


%%
%Gráfica de la solución
x_graf = linspace(min([x0, x1, xd0, xd1, xdd0, xdd1]), max([x0, x1, xd0, xd1, xdd0, xdd1]), 200);


dp = polyder(p);       
ddp = polyder(dp);     

y_graf = polyval(p, x_graf);
dy_graf = polyval(dp, x_graf);
ddy_graf = polyval(ddp, x_graf);

% 3. Graficar las 3 curvas en una sola ventana
figure;

% --- Gráfica 1: Polinomio P(x) ---
subplot(3, 1, 1);
plot(x_graf, y_graf, 'b-', 'LineWidth', 1.5); hold on;
plot([x0, x1], [y0, y1], 'ro', 'MarkerSize', 7, 'MarkerFaceColor', 'r');
title('Polinomio ajustado P(x)');
ylabel('P(x)');
legend('Curva P(x)', 'Puntos f(x)', 'Location', 'best');
grid on;

% --- Gráfica 2: Primera derivada P'(x) ---
subplot(3, 1, 2);
plot(x_graf, dy_graf, 'g-', 'LineWidth', 1.5); hold on;
plot([xd0, xd1], [dy0, dy1], 'ro', 'MarkerSize', 7, 'MarkerFaceColor', 'r');
title('Primera derivada P''(x)');
ylabel('P''(x)');
legend('Curva P''(x)', 'Puntos f''(x)', 'Location', 'best');
grid on;

% --- Gráfica 3: Segunda derivada P''(x) ---
subplot(3, 1, 3);
plot(x_graf, ddy_graf, 'm-', 'LineWidth', 1.5); hold on;
plot([xdd0, xdd1], [ddy0, ddy1], 'ro', 'MarkerSize', 7, 'MarkerFaceColor', 'r');
title('Segunda derivada P''''(x)');
xlabel('x');
ylabel('P''''(x)');
legend('Curva P''''(x)', 'Puntos f''''(x)', 'Location', 'best');
grid on;