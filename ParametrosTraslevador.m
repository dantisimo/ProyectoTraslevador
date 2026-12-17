% Parametros estáticos / constantes del traslevador en X
m_x = 6600; % Carga del traslevador [Kg]
J_m = 0.0818; % Momento de Inercia del motor [Kg*m^2]
g = 9.81; % Aceleración gravitacional [m/s^2]
peso = m_x * g; % Peso del traslevador [N]
r = 0.15; % Radio de la rueda [m]
i = 33; % factor de reducción
Km = 1; % Factor de proporcionalidad entre corriente del motor y torque

J_red = J_m + m_x*(r/i)^2;

Kp = 1;


%%
