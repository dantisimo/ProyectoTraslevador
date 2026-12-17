%% Consigna completa del transelevador: ida XY, recogida en Z y regreso XY
% Perfil trapezoidal de velocidad en cada movimiento (aceleracion constante a tramos).
%
% Secuencia:
%   1. Espera inicial t_0
%   2. X e Y van a la posicion de destino a la vez
%   3. Espera t_espera
%   4. Z sale (recogida)
%   5. Z regresa (con pausa opcional t_espera_Z entre ambos)
%   6. Espera t_espera
%   7. X e Y regresan a la posicion de espera (0, 0)
%
% Solo hay que modificar la seccion "Datos".
clear; clc; close all;

%% Datos (modificar aqui) --- cada columna es un eje: [X  Y  Z]
ejes  = {'X', 'Y', 'Z'};
pos_f = [10    12   -1  ];   % posicion de destino de cada eje [m] (se parte de 0)
v_max = [0.5   0.5   0.2];   % velocidad maxima de cada eje [m/s]
a     = [0.1   0.5   0.5];   % aceleracion de cada eje [m/s^2]

t_0        = 0;      % espera antes de arrancar y al terminar [s]
t_espera   = 0.5;   % espera entre XY y Z (para que el control se asiente) [s]
t_espera_Z = 2.5;      % pausa entre la salida y el regreso de Z [s]

dt = 1e-3;           % paso de tiempo para las graficas [s]

%% Definicion de las fases del ciclo
% Cada fase: que ejes se mueven, en que sentido y cuanto se espera antes.
%   sentido = +1 -> de 0 a pos_f (ida)
%   sentido = -1 -> de pos_f a 0 (vuelta)
fase_nombre  = {'Ida XY', 'Salida Z', 'Regreso Z', 'Regreso XY'};
fase_ejes    = {[1 2],    3,          3,           [1 2]};
fase_sentido = [+1,       +1,         -1,          -1];
fase_espera  = [t_0,      t_espera,   t_espera_Z,  t_espera];

%% Calculo de los tiempos de cada movimiento
% Para cada movimiento se guardan: eje, signo y los instantes t_0..t_3.
mov_eje = [];  mov_signo = [];  mov_a = [];
mov_t   = zeros(0, 4);          % [t_0  t_1  t_2  t_3] de cada movimiento

t_actual = 0;
fprintf('Fase        | Eje | t_0    | t_1    | t_2    | t_3    | v_pico\n');
fprintf('------------+-----+--------+--------+--------+--------+-------\n');
for f = 1:numel(fase_nombre)
    t_inicio = t_actual + fase_espera(f);   % todos los ejes de la fase arrancan juntos
    t_fin_fase = t_inicio;

    for k = fase_ejes{f}
        d = abs(pos_f(k));                      % distancia a recorrer
        signo = fase_sentido(f) * sign(pos_f(k));

        % Trapezoidal o triangular?
        if d >= v_max(k)^2 / a(k)
            v_pico = v_max(k);
        else
            v_pico = sqrt(d * a(k));
            fprintf('Aviso: eje %s en "%s" no llega a v_max (triangular).\n', ...
                ejes{k}, fase_nombre{f});
        end

        t_a = v_pico / a(k);               % tiempo de aceleracion (= desaceleracion)
        t_c = d / v_pico - v_pico / a(k);  % tiempo de crucero

        t0 = t_inicio;
        t1 = t0 + t_a;
        t2 = t1 + t_c;
        t3 = t2 + t_a;

        mov_eje(end+1)   = k;
        mov_signo(end+1) = signo;
        mov_a(end+1)     = a(k);
        mov_t(end+1, :)  = [t0 t1 t2 t3];

        fprintf('%-11s |  %s  | %6.2f | %6.2f | %6.2f | %6.2f | %5.3f\n', ...
            fase_nombre{f}, ejes{k}, t0, t1, t2, t3, v_pico);

        t_fin_fase = max(t_fin_fase, t3);   % la fase acaba cuando acaba su eje mas lento
    end
    t_actual = t_fin_fase;
end
t_final = t_actual + t_0;
fprintf('\nDuracion total del ciclo: %.2f s\n', t_final);

%% Construccion de las señales
% Cada movimiento aporta 4 escalones de aceleracion a su eje:
%   +a en t_0, -a en t_1, -a en t_2, +a en t_3  (multiplicados por el signo)
t = (0:dt:t_final)';
n_ejes = numel(ejes);
acel = zeros(numel(t), n_ejes);
escalon = @(t_salto) double(t >= t_salto);     % escalon unitario

for m = 1:numel(mov_eje)
    k  = mov_eje(m);
    tt = mov_t(m, :);
    acel(:, k) = acel(:, k) + mov_signo(m) * mov_a(m) * ...
        ( escalon(tt(1)) - escalon(tt(2)) - escalon(tt(3)) + escalon(tt(4)) );
end

vel = cumtrapz(t, acel);    % velocidad = integral de la aceleracion
pos = cumtrapz(t, vel);     % posicion  = integral de la velocidad

%fprintf('Posicion final de cada eje: X = %.4f m, Y = %.4f m, Z = %.4f m\n', pos(end, :));

%% Graficas en funcion del tiempo
colores = lines(n_ejes);
nombres_leyenda = strcat('Eje ', ejes);
senales  = {pos, vel, acel};
etiq_y   = {'Posición (m)', 'Velocidad (m/s)', 'Aceleración (m/s^2)'};

figure(1);
for sp = 1:3
    subplot(3, 1, sp); hold on; grid on;
    for k = 1:n_ejes
        plot(t, senales{sp}(:, k), 'LineWidth', 1.5, 'Color', colores(k, :));
    end
    % Lineas verticales: instantes t_n de cada movimiento, del color de su eje
    for m = 1:numel(mov_eje)
        xline(mov_t(m, :), '--', 'Color', colores(mov_eje(m), :), ...
            'HandleVisibility', 'off');
    end
    xlabel('Tiempo (s)'); ylabel(etiq_y{sp});
    xlim([0 t_final]);
end
subplot(3, 1, 1);
legend(nombres_leyenda);

%% Trayectoria en el espacio
figure(2); grid on; hold on; axis equal;
plot3(pos(:, 1), -pos(:, 3), pos(:, 2), 'LineWidth', 1.5);
plot3(0, 0, 0, 'go', 'MarkerFaceColor', 'g');                              % espera
plot3(pos_f(1), -pos_f(3), pos_f(2), 'rs', 'MarkerFaceColor', 'r');         % recogida
xlabel('X (m)'); zlabel('Y (m)'); ylabel('-Z (m)');
title('Trayectoria de la cuna en el espacio');
legend('Trayectoria', 'Posición de espera', 'Punto de recogida', 'Location', 'best');
view(-35, 25);