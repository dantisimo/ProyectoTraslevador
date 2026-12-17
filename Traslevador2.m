%% =====================================================================
%  TRANSELEVADOR - EJE X
%  Control en cascada (P de posicion + PI de velocidad, par ideal)
%  con prealimentacion opcional de velocidad y de par.
%  Consigna: perfil trapezoidal de velocidad (aceleracion constante).
%
%  Todas las variables modificables estan en la seccion 1.
%  Compatible con MATLAB (Control System Toolbox para la seccion 6).
% =====================================================================
clear; clc; close all;

%% 1. PARAMETROS (modificar aqui) ======================================

% --- Mecanica del eje ---
m_X      = 6600;        % masa en movimiento [kg]
r        = 0.20;        % radio de la rueda motriz [m]
i_red    = 59.92;       % relacion de reduccion (catalogo, R97DRN100LS4)
n_m      = 1450;        % velocidad nominal del motor [rpm]
J_m      = 82.70e-4;    % inercia motor+reductora referida al motor [kg m^2] (catalogo)
P_nom    = 2200;        % potencia nominal del motor [W]
K_m      = 1;           % Factor de proporcionalidad entre Torque/corriente [N*m/A]

% --- Ruedas (inercia de rotacion; su traslacion ya esta en m_X) ---
incluir_ruedas = false;  % true = sumar su inercia a J_red
n_ruedas = 2;           % ruedas que giran con el carro
J_rueda  = 1.58;        % inercia de cada rueda [kg m^2] (disco: 0.5*m*r^2)

% --- Eje vertical (para reutilizar el script en el eje Y) ---
vertical = false;       % true = hay par de gravedad (eje Y)
g        = 9.81;        % [m/s^2]

% --- Consigna (perfil trapezoidal) ---
x0       = 0;           % posicion inicial [m]
xf       = 10;           % posicion final [m] (grupo G4: x = 10 m)
v_max    = 0.5;         % velocidad maxima [m/s]
a_max    = 0.5;         % aceleracion constante [m/s^2]
t_inicio = 0.5;         % tiempo de espera antes de arrancar [s]
t_extra  = 2.0;         % tiempo simulado tras terminar la consigna [s]

% --- Diseno del lazo de velocidad (PI) ---
f_vel    = 5;           % frecuencia de cruce del lazo de velocidad [Hz]
zeta_vel = 1.0;         % amortiguamiento deseado del lazo de velocidad

% --- Diseno del lazo de posicion (P) ---
n_pos    = 4;           % w_c,pos = w_c,vel / n_pos  (separacion de lazos)

% --- Prealimentaciones ---
usar_ff_vel = true;     % sumar la velocidad de referencia al lazo de velocidad
usar_ff_par = true;     % sumar J_red*theta_dd_ref (+ gravedad) al par

% --- Actuador ---
factor_sobrecarga = 2.0;    % par maximo = factor * par nominal
usar_saturacion   = true;

% --- Perturbacion de par de carga (escalon) ---
T_pert   = 0;           % [N m] en el eje del motor (0 = sin perturbacion)
t_pert   = 6;           % instante del escalon [s]

% --- Simulacion ---
dt       = 1e-4;        % paso de integracion [s]
comparar_casos = true;  % true = compara sin FF / FF vel / FF vel+par

%% 2. PARAMETROS DERIVADOS =============================================
w_nom   = n_m*2*pi/60;                 % [rad/s]
rho     = r/i_red;                     % x = rho*theta_m [m/rad]
J_red   = J_m + m_X*rho^2;
if incluir_ruedas
    J_red = J_red + n_ruedas*J_rueda/i_red^2;
end
T_nom   = P_nom/w_nom;                 % par nominal [N m]
T_max   = factor_sobrecarga*T_nom;
T_grav  = vertical*m_X*g*rho;          % par de gravedad reducido [N m]

% PI de velocidad: C(s) = K (s + a)/s,  con cruce en w_c y amortiguamiento zeta
w_c     = 2*pi*f_vel;
w_n     = w_c/sqrt(2*zeta_vel^2 + sqrt(4*zeta_vel^4 + 1));
a_pi = 0;
% a_pi    = w_n/(2*zeta_vel);            % cero del PI [rad/s]
K_v = J_red*w_c/(K_m*rho);
% K_v     = 2*zeta_vel*w_n*J_red;        % ganancia proporcional [N m s/rad]
K_i     = K_v*a_pi;                    % ganancia integral [N m/rad]
PM      = atan(w_c/a_pi)*180/pi;       % margen de fase [deg]

% P de posicion
K_p     = w_c/n_pos;                   % [1/s]

fprintf('=== Parametros ===\n');
fprintf('J_red = %.4f kg m^2 (carga %.4f, motor %.4f)\n', J_red, m_X*rho^2, J_m);
fprintf('Par nominal = %.2f N m, par maximo = %.2f N m\n', T_nom, T_max);
fprintf('PI velocidad: K = %.3f, a = %.3f rad/s, Ki = %.3f, PM = %.1f deg\n', K_v, a_pi, K_i, PM);
fprintf('P posicion:   Kp = %.3f 1/s (w_c,pos = %.2f Hz)\n', K_p, K_p/2/pi);

%% 3. CONSIGNA: PERFIL TRAPEZOIDAL (o triangular si no da tiempo) ======
d   = abs(xf - x0);  sgn = sign(xf - x0);
if d >= v_max^2/a_max
    v_pk = v_max;  t_a = v_max/a_max;  t_c = (d - v_max^2/a_max)/v_max;
else
    v_pk = sqrt(d*a_max);  t_a = v_pk/a_max;  t_c = 0;   % perfil triangular
end
t_mov = 2*t_a + t_c;
t     = (0:dt:(t_inicio + t_mov + t_extra))';
tau   = t - t_inicio;
N     = numel(t);

a_ref = zeros(N,1); v_ref = zeros(N,1); x_ref = x0*ones(N,1);
for k = 1:N
    s = tau(k);
    if s <= 0
        a_ref(k) = 0; v_ref(k) = 0; x_ref(k) = x0;
    elseif s <= t_a
        a_ref(k) = a_max; v_ref(k) = a_max*s; x_ref(k) = x0 + sgn*0.5*a_max*s^2;
    elseif s <= t_a + t_c
        a_ref(k) = 0; v_ref(k) = v_pk; x_ref(k) = x0 + sgn*(0.5*a_max*t_a^2 + v_pk*(s - t_a));
    elseif s <= t_mov
        sd = s - t_a - t_c;
        a_ref(k) = -a_max; v_ref(k) = v_pk - a_max*sd;
        x_ref(k) = x0 + sgn*(0.5*a_max*t_a^2 + v_pk*t_c + v_pk*sd - 0.5*a_max*sd^2);
    else
        a_ref(k) = 0; v_ref(k) = 0; x_ref(k) = xf;
    end
end
a_ref = sgn*a_ref;  v_ref = sgn*v_ref;

% En coordenadas del motor (theta_m = 0 en x0)
th_ref  = (x_ref - x0)/rho;
w_ref   = v_ref/rho;
al_ref  = a_ref/rho;

fprintf('Consigna: t_acel = %.2f s, t_crucero = %.2f s, t_total = %.2f s\n', t_a, t_c, t_mov);

%% 4. SIMULACION DEL LAZO EN CASCADA ===================================
if comparar_casos
    casos = [0 0; 1 0; 1 1];           % [ff_vel ff_par]
    nombres = {'Solo realimentacion', 'FF velocidad', 'FF velocidad + par'};
else
    casos = [usar_ff_vel usar_ff_par];
    nombres = {'Caso configurado'};
end
nc  = size(casos,1);
X   = zeros(N,nc); V = zeros(N,nc); T = zeros(N,nc);

for c = 1:nc
    ffv = casos(c,1);  ffp = casos(c,2);
    th = 0; w = 0; integ = 0;
    for k = 1:N
        % Lazo de posicion (P) + prealimentacion de velocidad
        e_pos = th_ref(k) - th;
        w_set = K_p*e_pos + ffv*w_ref(k);
        % Lazo de velocidad (PI) + prealimentacion de par
        e_vel = w_set - w;
        integ_new = integ + e_vel*dt;
        T_ff  = ffp*(J_red*al_ref(k) + T_grav);
        T_cmd = K_v*e_vel + K_i*integ_new + T_ff;
        % Saturacion con anti-windup (integracion condicional)
        if usar_saturacion && abs(T_cmd) > T_max
            T_cmd = sign(T_cmd)*T_max;
            if sign(e_vel) ~= sign(T_cmd), integ = integ_new; end
        else
            integ = integ_new;
        end
        % Planta: J_red*theta_dd = T_m - T_carga
        T_carga = T_grav + T_pert*(t(k) >= t_pert);
        al = (T_cmd - T_carga)/J_red;
        w  = w + al*dt;
        th = th + w*dt;
        X(k,c) = x0 + rho*th;  V(k,c) = rho*w;  T(k,c) = T_cmd;
    end
end

%% 5. RESULTADOS =======================================================
fprintf('\n=== Resultados ===\n');
idx_fin = find(t >= t_inicio + t_mov, 1);
for c = 1:nc
    e = x_ref - X(:,c);
    fuera = find(abs(e(idx_fin:end)) > 1e-3, 1, 'last');
    if isempty(fuera), t_est = 0; else, t_est = t(idx_fin + fuera) - t(idx_fin); end
    fprintf('%-22s | err max = %7.2f mm | err final = %6.3f mm | t(|e|<1mm) = %5.2f s | par max = %5.2f N m\n', ...
        nombres{c}, 1e3*max(abs(e)), 1e3*abs(e(end)), t_est, max(abs(T(:,c))));
end

col = lines(nc);
figure('Name','Eje X - cascada','Color','w');
subplot(4,1,1); plot(t, x_ref, 'k--', 'LineWidth', 1.2); hold on;
for c = 1:nc, plot(t, X(:,c), 'Color', col(c,:)); end
grid on; xlabel('t [s]'); ylabel('x [m]'); title('Posicion'); legend(['Consigna', nombres], 'Location', 'southeast');
subplot(4,1,2); hold on;
for c = 1:nc, plot(t, 1e3*(x_ref - X(:,c)), 'Color', col(c,:)); end
yline(1,'k:'); yline(-1,'k:'); grid on; xlabel('t [s]'); ylabel('e_x [mm]'); title('Error de seguimiento'); legend(nombres);
subplot(4,1,3); plot(t, v_ref, 'k--', 'LineWidth', 1.2); hold on;
for c = 1:nc, plot(t, V(:,c), 'Color', col(c,:)); end
grid on; xlabel('t [s]'); ylabel('v [m/s]'); title('Velocidad');
subplot(4,1,4); hold on;
for c = 1:nc, plot(t, T(:,c), 'Color', col(c,:)); end
yline(T_max,'r:'); yline(-T_max,'r:'); yline(T_nom,'k:'); yline(-T_nom,'k:');
grid on; xlabel('t [s]'); ylabel('T_m [N m]'); title('Par del motor');

%% 6. FUNCIONES DE TRANSFERENCIA Y BODE (punto 7) ======================
if exist('tf','file') == 2 || exist('tf','builtin') == 5
    s   = tf('s');
    G   = 1/(J_red*s);                      % omega_m / T_m
    Cv  = K_v*(s + a_pi)/s;                 % PI de velocidad
    Lv  = Cv*G;
    Tv  = feedback(Lv, 1);                  % omega / omega_set
    % Posicion real / referencia (sin prealimentacion), en metros
    Tx_ref  = minreal(feedback(K_p*Tv/s, 1));
    % Posicion real / par de carga: x/T_L = -rho*s / (J s^3 + K s^2 + K(a+Kp) s + K a Kp)
    Tx_load = minreal(-rho*s/(J_red*s^3 + K_v*s^2 + K_v*(a_pi + K_p)*s + K_v*a_pi*K_p));

    figure('Name','Lazo de velocidad','Color','w');
    subplot(1,2,1); margin(Lv); grid on;
    subplot(1,2,2); rlocus(Lv); hold on; p = pole(Tv);
    plot(real(p), imag(p), 'rs', 'MarkerSize', 9, 'LineWidth', 1.5); sgrid(zeta_vel, w_n);

    figure('Name','Punto 7','Color','w');
    subplot(1,2,1); bode(Tx_ref); grid on; title('x(s)/x_{ref}(s)');
    subplot(1,2,2); bode(Tx_load); grid on; title('x(s)/T_{carga}(s) [m/(N m)]');

    fprintf('\nAncho de banda velocidad (LC): %.2f Hz\n', bandwidth(Tv)/2/pi);
    fprintf('Ancho de banda posicion (LC):  %.2f Hz\n', bandwidth(Tx_ref)/2/pi);
else
    fprintf('\n(Seccion 6 omitida: requiere Control System Toolbox)\n');
end