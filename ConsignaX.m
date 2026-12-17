% Desarrollo de Consiga
a = 0.5; % m/s2
v_max = 0.2 % m/s
xf = 1;

% Fase Cero: Esperar
t_0 = 1 ;

% Fase Uno: Fase de aceleración
t_a = v_max/a;
t_1 = t_0 + t_a;

% Fase Dos: Fase de velocidad constante
% tiempo de crucero = tiempo de velocidad constante - Fase de desaceleración 
t_c = xf/v_max - v_max/a;
t_2 = t_1 + t_c;

% Fase Tres: Fase de desaceleración
t_d = v_max/a;
t_3 = t_2 + t_d;
t_4 = t_3 + t_0;

syms t
a_graph = a*(heaviside(t-t_0) - heaviside(t-t_1)) + ...
          -a*(heaviside(t-t_2)-heaviside(t-t_3)) ;

v_graph = int(a_graph, t);
x_graph = int(v_graph, t);
% Graph functions
figure(1);
subplot(3,1,1);
fplot(x_graph, [0 t_4],LineWidth=1.5); grid on;
hold on
xline([t_0,t_1,t_2,t_3],'--',["t_0","t_1","t_2","t_3"],'LabelVerticalAlignment','bottom');
hold off
xlabel('Tiempo (s)');
ylabel('Posición (m)');
subplot(3,1,2);
fplot(v_graph, [0 t_4],LineWidth=1.5); grid on;
hold on
xline([t_0,t_1,t_2,t_3],'--',["t_0","t_1","t_2","t_3"],'LabelVerticalAlignment','bottom');
hold off
xlabel('Tiempo (s)');
ylabel('velocidad (m/s)');
subplot(3,1,3);
fplot(a_graph, [0 t_4], LineWidth=1.5); grid on;
hold on
xline([t_0,t_1,t_2,t_3],'--',["t_0","t_1","t_2","t_3"],'LabelVerticalAlignment','bottom');
hold off
xlabel('Tiempo (s)');
ylabel('Aceleracion (m/s^2)');

%%
clc, clear;
syms a_x
v_max = 0.5;
x_f = 10;
y_f = 12;

a_y = a_x*v_max^2 /(a_x*(x_f-y_f)+v_max^2);

figure(2)
fplot(a_y, [0 0.15], LineWidth=1.5);
grid on;
xlabel('Aceleración en x (m/s^2)');
ylabel('Aceleración en y (m/s^2)');
title('Relación entre aceleraciones');

%% Desarrollo de consigna para los ejes X e Y al mismo tiempo
% Perfil trapezoidal de velocidad (aceleracion constante a tramos).
% Solo hay que cambiar los vectores de la seccion "Datos".
% Cada posicion del vector corresponde a un eje: [X  Y]
clear; clc; close all;

% Datos (modificar aqui)
ejes  = ["X", "Y"];      % nombres de los ejes
pos_f = [10   12 ];      % posicion final de cada eje [m] (se parte de 0)
v_max = [0.5  0.5];      % velocidad maxima de cada eje [m/s]
a     = [0.1  0.5];      % aceleracion de cada eje [m/s^2]
t_0   = 1;               % tiempo de espera antes de arrancar [s] (comun)

dt    = 1e-3;            % paso de tiempo para las graficas [s]

% Calculo de los tiempos de cada fase (eje por eje)
n_ejes = numel(pos_f);
t_1 = zeros(1, n_ejes);
t_2 = zeros(1, n_ejes);
t_3 = zeros(1, n_ejes);
v_pico = zeros(1, n_ejes);

for k = 1:n_ejes
    % Comprobar si da tiempo a llegar a la velocidad maxima
    if pos_f(k) >= v_max(k)^2 / a(k)
        v_pico(k) = v_max(k);                 % perfil trapezoidal
    else
        v_pico(k) = sqrt(pos_f(k) * a(k));    % perfil triangular
        fprintf('Aviso: el eje %s no llega a v_max (perfil triangular).\n', ejes(k));
    end

    % Fase uno: aceleracion
    t_a    = v_pico(k) / a(k);
    t_1(k) = t_0 + t_a;

    % Fase dos: velocidad constante (crucero)
    t_c    = pos_f(k) / v_pico(k) - v_pico(k) / a(k);
    t_2(k) = t_1(k) + t_c;

    % Fase tres: desaceleracion
    t_d    = v_pico(k) / a(k);
    t_3(k) = t_2(k) + t_d;
end

% Tiempo final de las graficas: el eje que mas tarda + el tiempo de espera
t_4 = max(t_3) + t_0;

% Tabla de resultados en la ventana de comandos
fprintf('\n Eje |  t_0   |  t_1   |  t_2   |  t_3   | v_pico [m/s]\n');
fprintf('-----+--------+--------+--------+--------+-------------\n');
for k = 1:n_ejes
    fprintf('  %s  | %6.2f | %6.2f | %6.2f | %6.2f | %6.3f\n', ...
        ejes(k), t_0, t_1(k), t_2(k), t_3(k), v_pico(k));
end

% Construccion de las señales
% Aceleracion como suma de escalones; velocidad y posicion integrando.
t = (0:dt:t_4)';
acel = zeros(numel(t), n_ejes);
vel  = zeros(numel(t), n_ejes);
pos  = zeros(numel(t), n_ejes);

for k = 1:n_ejes
    escalon = @(t_salto) double(t >= t_salto);      % escalon unitario
    acel(:,k) =  a(k) * (escalon(t_0)    - escalon(t_1(k))) ...
               - a(k) * (escalon(t_2(k)) - escalon(t_3(k)));
    vel(:,k)  = cumtrapz(t, acel(:,k));             % integral de la aceleracion
    pos(:,k)  = cumtrapz(t, vel(:,k));              % integral de la velocidad
end

% Graficas en funcion del tiempo
colores = lines(n_ejes);
figure(1);

subplot(3,1,1); hold on; grid on;
for k = 1:n_ejes
    plot(t, pos(:,k), 'LineWidth', 1.5, 'Color', colores(k,:));
end
xlabel('Tiempo (s)'); ylabel('Posición (m)');
legend("Eje " + ejes, 'Location', 'northwest');

subplot(3,1,2); hold on; grid on;
for k = 1:n_ejes
    plot(t, vel(:,k), 'LineWidth', 1.5, 'Color', colores(k,:));
end
xlabel('Tiempo (s)'); ylabel('Velocidad (m/s)');

subplot(3,1,3); hold on; grid on;
for k = 1:n_ejes
    plot(t, acel(:,k), 'LineWidth', 1.5, 'Color', colores(k,:));
end
xlabel('Tiempo (s)'); ylabel('Aceleración (m/s^2)');

% Lineas verticales con los instantes de cambio de cada eje
for sp = 1:3
    subplot(3,1,sp);
    for k = 1:n_ejes
        xline([t_0, t_1(k), t_2(k), t_3(k)], '--', 'Color', colores(k,:), ...
            'HandleVisibility', 'off');
    end
end

% Trayectoria en el plano X-Y (solo si hay al menos dos ejes)
if n_ejes >= 2
    figure(2); grid on; hold on; axis equal;
    plot(pos(:,1), pos(:,2), 'LineWidth', 1.5);
    plot(pos(1,1), pos(1,2), 'go', 'MarkerFaceColor', 'g');       % inicio
    plot(pos(end,1), pos(end,2), 'rs', 'MarkerFaceColor', 'r');   % final
    xlabel("Posición eje " + ejes(1) + " (m)");
    ylabel("Posición eje " + ejes(2) + " (m)");
    title('Trayectoria de la cuna en el plano XY');
    legend('Trayectoria', 'Inicio', 'Final', 'Location', 'southeast');
end

%% Consigna Z
syms a_z
z_f = 1; % m
v_maxz = 0.2 % m/s
t = z_f/v_maxz+v_maxz/a_z;
figure(3)
fplot(t,[-0.1,1.5]), grid on;
hold on
yline(5,'--')
hold off
xlabel('Aceleración de Eje Z a_z')
ylabel('Tiempo necesario para realizar la operación t_f')
title('Aceleración y tiempo necesario para realizar la operación')