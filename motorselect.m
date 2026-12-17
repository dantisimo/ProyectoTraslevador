function [i, T_m, P_max] = motorselect(n_nom, v_max, m, r, a, vertical)

arguments
    % n_nom = Velocidad angular nominal en [rpms] = [rev/min]
    n_nom    (1,1) double {mustBePositive}
    % v_max = velocidad máxima de avance del traslevador [m/s]
    v_max    (1,1) double {mustBePositive}
    % m = masa de la carga [kg]
    m        (1,1) double {mustBePositive} = 6600
    % Radio del engrane/sprocket o relación del husillo [m]
    % Necesario para relacionar v_lineal, con v_angular
    r        (1,1) double {mustBePositive} = 0.20
    % a = aceleración [m/s^2]
    a        (1,1) double {mustBePositive} = 0.5
    % definir si el traslevador debe lidiar con la inercia solamente, o con
    % la gravedad también
    vertical (1,1) logical = false
end

g = 9.81;  % m/s^2

if v_max > 4
    error('motorselect:vmax', ...
          'La velocidad de avance (%.2f m/s) supera el máximo contemplado de 4 m/s.', v_max);
end

% Velocidad del motor en rad/s. 2PI rads/ 1 min = 2*PI rads/ 60 seg
w_nom = n_nom * 2*pi/60;

% Relación de reducción: v = w_m * r / i
i = w_nom * r / v_max;

% Fuerza máxima (final de la fase de aceleración)
if vertical
    F_max = m * (a + g);
else
    F_max = m * a;
end

% Potencia máxima y par en el motor
P_max = F_max * v_max;
T_m   = F_max * r/i;
end