%% =====================================================================
%  TRANSELEVADOR - EJES X, Y, Z
%  Control en cascada por eje: P de posicion + PI de velocidad
%  (sin prealimentacion). Par = K_m * corriente, respuesta instantanea.
%
%  Secuencia de movimientos (igual que Consigna_XYZ.m):
%    1. Espera t_0
%    2. X e Y van al destino a la vez
%    3. Espera t_espera
%    4. Z sale (recogida)
%    5. Pausa t_espera_Z  -> en este intervalo se recoge el pale (+100 kg)
%    6. Z regresa
%    7. Espera t_espera
%    8. X e Y regresan a (0, 0)
%
%  Todo lo modificable esta en las secciones 1, 2 y 3.
%  Cada vector tiene una columna por eje: [X  Y  Z]
% =====================================================================
clear; clc; close all;

ejes   = {'X', 'Y', 'Z'};
n_ejes = 3;

%% 1. MECANICA Y MOTORREDUCTORES (catalogo SEW) ========================
m_vacio  = [6500    1500    500 ];   % masa en movimiento sin pale [kg]
dm_carga = 100;                      % masa del pale [kg]

r        = [0.15    0.10    0.05];   % radio rueda / tambor / pinon [m]
i_red    = [42.87   27.58   31.94];  % relacion de reduccion
n_m      = [1435    1473    1380];   % velocidad nominal del motor [rpm]
J_m      = [17.50   821.30  2.90]*1e-4;   % inercia motor+reductora [kg m^2]
P_nom    = [550     11000   120 ];   % potencia nominal [W]
K_m      = [1       1       1   ];   % constante par/corriente [N m/A]
vertical = [false   true    false];  % true = el eje vence la gravedad
g        = 9.81;                     % [m/s^2]

factor_sobrecarga = 2.0;   % par maximo = factor * par nominal (ver catalogo)
usar_saturacion   = true;

%% 2. CONSIGNA (igual que Consigna_XYZ.m) ==============================
pos_f = [10    12   -1  ];   % posicion de destino [m] (se parte de 0)
v_max = [0.5   0.5   0.2];   % velocidad maxima [m/s]
a_max = [0.1   0.5   0.5];   % aceleracion [m/s^2]

t_0        = 0.5;   % espera antes de arrancar y al final [s]
t_espera   = 0.5;   % espera entre XY y Z [s]
t_espera_Z = 2;   % pausa entre salida y regreso de Z (recogida) [s]

dt = 1e-4;          % paso de simulacion [s]

%% 3. CONTROLADORES ====================================================
% modo_control = 'diseno' -> ganancias calculadas a partir de f_vel, zeta y n_pos
% modo_control = 'manual' -> se usan directamente Kv_man, Ki_man, Kp_man
modo_control = 'manual';

% --- Parametros de diseno (modo 'diseno') ---
f_vel       = [5     5     5   ];   % cruce del lazo de velocidad [Hz]
zeta_vel    = [1     1     1   ];   % amortiguamiento del lazo de velocidad
usar_integral = [true  true  true];   % false -> PI se reduce a P (a = 0)
n_pos       = [4     4     4   ];   % w_c,pos = w_c,vel / n_pos
masa_diseno = 'cargado';            % 'vacio' o 'cargado': masa con la que se sintoniza

% --- Ganancias manuales (modo 'manual') ---
% PI de velocidad: i_ref = Kv*e_w + Ki*int(e_w)   ;   P de posicion: w_ref = Kp*e_theta

Kv_man = [2.5    2.2    0.054];     % [A s/rad]
Ki_man = [19     24     0.41 ];     % [A/rad]
Kp_man = [7.85   7.85   7.85 ];     % [1/s]

%Kv_man = J_red(1,:)*2*pi.*f_vel
Ki_man = [0,0,0]
Kp_man = f_vel*2*pi/4
%% 4. PARAMETROS DERIVADOS =============================================
w_nom  = n_m*2*pi/60;               % [rad/s]
rho    = r./i_red;                  % x = rho*theta_m [m/rad]
T_nom  = P_nom./w_nom;              % par nominal [N m]
T_max  = factor_sobrecarga.*T_nom;  % par maximo [N m] (admite escalar o vector por eje)

% --- Masas e inercias reducidas en forma de matriz 2x3 ---
%   Filas:    1 = sin pale (vacio),  2 = con pale (cargado)
%   Columnas: 1 = X,  2 = Y,  3 = Z
%   Ejemplos: J_red(2,3) -> inercia de Z con pale
%             J_red(:,2) -> inercia de Y sin y con pale
%             J_red(estado.cargado, eje.Y)  (mismo dato, con nombres)
estado = struct('vacio', 1, 'cargado', 2);
eje    = struct('X', 1, 'Y', 2, 'Z', 3);

m_red  = [m_vacio;                    % masa en movimiento [kg]
          m_vacio + dm_carga];
J_red  = J_m + m_red.*rho.^2;         % inercia reducida al motor [kg m^2]
T_grav = vertical.*m_red.*g.*rho;     % par de gravedad reducido [N m] (0 en X y Z)

Kv_man = J_red(2,:)*2*pi.*f_vel

w_c = f_vel(2)*2*pi
a = w_c/2*sqrt(sqrt(5)-2);
K_dummy = 4*J_red(2,2)*a
Kv_man(2) = K_dummy
Ki_man(2) = K_dummy*a
% Tabla para consultar en la ventana de comandos (p. ej. Tabla_J{'cargado','Y'})
Tabla_J = array2table(J_red, 'VariableNames', ejes, 'RowNames', {'vacio', 'cargado'});

% Inercia con la que se sintonizan los controladores
J_dis = J_red(estado.(masa_diseno), :);

Kv = zeros(1,n_ejes); Ki = zeros(1,n_ejes); Kp = zeros(1,n_ejes); a_pi = zeros(1,n_ejes);
for k = 1:n_ejes
    if strcmp(modo_control, 'diseno')
        w_c = 2*pi*f_vel(k);
        if usar_integral(k)
            z   = zeta_vel(k);
            w_n = w_c/sqrt(2*z^2 + sqrt(4*z^4 + 1));
            a_pi(k) = w_n/(2*z);                     % cero del PI [rad/s]
            Kv(k)   = 2*z*w_n*J_dis(k)/K_m(k);       % ganancia proporcional
        else
            a_pi(k) = 0;
            Kv(k)   = J_dis(k)*w_c/K_m(k);           % solo P: cruce en w_c
        end
        Ki(k) = Kv(k)*a_pi(k);
        Kp(k) = w_c/n_pos(k);
    else
        Kv(k) = Kv_man(k);  Ki(k) = Ki_man(k);  Kp(k) = Kp_man(k);
        a_pi(k) = Ki(k)/Kv(k);
    end
end

fprintf('=== Motorreductores y controladores ===\n');
fprintf('Eje | J_red vacio | J_red cargado | T_nom  | T_max  |   Kv     |   Ki     |  Kp\n');
for k = 1:n_ejes
    fprintf(' %s  |  %8.5f   |   %8.5f    | %6.2f | %6.2f | %8.4f | %8.4f | %5.2f\n', ...
        ejes{k}, J_red(1,k), J_red(2,k), T_nom(k), T_max(k), Kv(k), Ki(k), Kp(k));
end
disp(' '); disp('Inercia reducida J_red [kg m^2] (filas: vacio / cargado):'); disp(Tabla_J);

%% 5. CONSIGNA: TIEMPOS DE CADA MOVIMIENTO =============================
% Fases: que ejes se mueven, sentido (+1 ida, -1 vuelta) y espera previa
fase_campo   = {'ida',   'salida', 'regreso', 'vuelta'};
fase_ejes    = {[1 2],   3,        3,         [1 2]};
fase_sentido = [+1,      +1,       -1,        -1];
fase_espera  = [t_0,     t_espera, t_espera_Z, t_espera];

% tiempos.<eje>.<fase> = [t_0 t_1 t_2 t_3]   (p. ej. tiempos.X.ida(2) es t_1 de X en la ida)
tiempos = struct();
mov_eje = []; mov_signo = []; mov_t = zeros(0,4);

t_actual = 0;
fprintf('\n=== Consigna ===\nFase     | Eje |  t_0   |  t_1   |  t_2   |  t_3\n');
for f = 1:numel(fase_campo)
    t_ini = t_actual + fase_espera(f);
    t_fin = t_ini;
    for k = fase_ejes{f}
        d = abs(pos_f(k));
        if d >= v_max(k)^2/a_max(k), v_pk = v_max(k); else, v_pk = sqrt(d*a_max(k)); end
        t_a = v_pk/a_max(k);
        t_c = d/v_pk - v_pk/a_max(k);
        tt  = [t_ini, t_ini + t_a, t_ini + t_a + t_c, t_ini + 2*t_a + t_c];

        tiempos.(ejes{k}).(fase_campo{f}) = tt;
        mov_eje(end+1)   = k;
        mov_signo(end+1) = fase_sentido(f)*sign(pos_f(k));
        mov_t(end+1,:)   = tt;
        fprintf('%-8s |  %s  | %6.2f | %6.2f | %6.2f | %6.2f\n', fase_campo{f}, ejes{k}, tt);
        t_fin = max(t_fin, tt(4));
    end
    t_actual = t_fin;
end
t_final = t_actual + t_0;

% Instante de recogida: a mitad de la pausa de Z en la posicion de destino
t_carga = tiempos.Z.salida(4) + t_espera_Z/2;
fprintf('\nRecogida del pale (+%d kg) en t = %.2f s\nDuracion del ciclo: %.2f s\n', ...
    dm_carga, t_carga, t_final);

% Señales de referencia: aceleracion por escalones -> velocidad -> posicion
t = (0:dt:t_final)';
N = numel(t);
a_ref = zeros(N, n_ejes);
for m = 1:numel(mov_eje)
    k = mov_eje(m);  tt = mov_t(m,:);
    a_ref(:,k) = a_ref(:,k) + mov_signo(m)*a_max(k)* ...
        ((t >= tt(1)) - (t >= tt(2)) - (t >= tt(3)) + (t >= tt(4)));
end
v_ref = cumtrapz(t, a_ref);
x_ref = cumtrapz(t, v_ref);

%% 6. SIMULACION: CASCADA P (posicion) + PI (velocidad) POR EJE ========
X = zeros(N, n_ejes);  V = zeros(N, n_ejes);  T = zeros(N, n_ejes);
fila_J = 1 + (t >= t_carga);                   % fila de J_red: 1 antes de recoger, 2 despues

for k = 1:n_ejes
    th_ref = x_ref(:,k)/rho(k);                % referencia en coordenadas del motor
    th = 0; w = 0; integ = 0;
    for n = 1:N
        % Inercia y gravedad actuales: se leen de las matrices 2x3 (fila 1 vacio, fila 2 cargado)
        J_act = J_red(fila_J(n), k);           % inercia segun haya o no pale
        T_g   = T_grav(fila_J(n), k);          % par de gravedad reducido

        % Lazo de posicion (P)
        w_set = Kp(k)*(th_ref(n) - th);
        % Lazo de velocidad (PI) -> corriente -> par
        e_w   = w_set - w;
        integ_new = integ + e_w*dt;
        T_cmd = K_m(k)*(Kv(k)*e_w + Ki(k)*integ_new);
        % Saturacion con anti-windup (integracion condicional)
        if usar_saturacion && abs(T_cmd) > T_max(k)
            T_cmd = sign(T_cmd)*T_max(k);
            if sign(e_w) ~= sign(T_cmd), integ = integ_new; end
        else
            integ = integ_new;
        end
        % Planta: J_act * theta_dd = T_m - T_g
        al = (T_cmd - T_g)/J_act;
        w  = w + al*dt;
        th = th + w*dt;

        X(n,k) = rho(k)*th;  V(n,k) = rho(k)*w;  T(n,k) = T_cmd;
    end
end
E = x_ref - X;                                  % error de seguimiento [m]

%% 7. RESULTADOS =======================================================
fprintf('\n=== Resultados ===\n');
fprintf('Eje | err max [mm] | err final [mm] | par max [N m] (nominal %s)\n', '');
for k = 1:n_ejes
    fprintf(' %s  |   %8.2f   |    %8.3f    |  %7.2f  (%.2f)\n', ejes{k}, ...
        1e3*max(abs(E(:,k))), 1e3*abs(E(end,k)), max(abs(T(:,k))), T_nom(k));
end

% Error al terminar cada movimiento y al terminar su espera posterior
fprintf('\nError al llegar (t_3) y tras la espera siguiente:\n');
for k = 1:n_ejes
    campos = fieldnames(tiempos.(ejes{k}));
    for c = 1:numel(campos)
        t3 = tiempos.(ejes{k}).(campos{c})(4);
        n3 = find(t >= t3, 1);
        n4 = find(t >= t3 + t_espera, 1);  if isempty(n4), n4 = N; end
        fprintf('  %s %-8s: e(t_3) = %7.3f mm,  e(t_3 + %.2f s) = %7.3f mm\n', ...
            ejes{k}, campos{c}, 1e3*E(n3,k), t_espera, 1e3*E(n4,k));
    end
end

% --- Graficas: una columna por eje ---
etiq = {'Posición (m)', 'Error (mm)', 'Velocidad (m/s)', 'Par motor (N m)'};
figure('Name', 'Cascada P + PI - ejes X, Y, Z', 'Color', 'w');
for k = 1:n_ejes
    datos = {[x_ref(:,k) X(:,k)], 1e3*E(:,k), [v_ref(:,k) V(:,k)], T(:,k)};
    for fila = 1:4
        subplot(4, n_ejes, (fila-1)*n_ejes + k); hold on; grid on;
        y = datos{fila};
        if size(y,2) == 2
            plot(t, y(:,1), 'k--', 'LineWidth', 1.0);
            plot(t, y(:,2), 'LineWidth', 1.3);
        else
            plot(t, y, 'LineWidth', 1.3);
        end
        if fila == 2, yline(1,'r:'); yline(-1,'r:'); end
        if fila == 4, yline(T_max(k),'r:'); yline(-T_max(k),'r:'); yline(T_nom(k),'k:'); yline(-T_nom(k),'k:'); end
        % Instantes t_n del eje y momento de la recogida
        campos = fieldnames(tiempos.(ejes{k}));
        for c = 1:numel(campos)
            xline(tiempos.(ejes{k}).(campos{c}), ':', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off');
        end
        xline(t_carga, 'm-', 'HandleVisibility', 'off');
        xlim([0 t_final]);
        if fila == 1, title(['Eje ' ejes{k}]); end
        if k == 1, ylabel(etiq{fila}); end
        if fila == 4, xlabel('Tiempo (s)'); end
    end
end
subplot(4, n_ejes, 1); legend('Consigna', 'Real', 'Location', 'best');

%% 8. FUNCIONES DE TRANSFERENCIA (masa de diseno) =====================
if exist('tf','file') == 2 || exist('tf','builtin') == 5
    s = tf('s');
    figure('Name', 'Bode por eje', 'Color', 'w');
    for k = 1:n_ejes
        G  = K_m(k)/(J_dis(k)*s);                 % omega / i
        Cv = Kv(k) + Ki(k)/s;                      % PI de velocidad
        Lv = Cv*G;
        Tv = feedback(Lv, 1);
        Tx_ref  = minreal(feedback(Kp(k)*Tv/s, 1));                 % x/x_ref
        Tx_load = minreal(-rho(k)*s/(J_dis(k)*s^3 + K_m(k)*Kv(k)*s^2 + ...
                  K_m(k)*(Ki(k) + Kv(k)*Kp(k))*s + K_m(k)*Ki(k)*Kp(k)));  % x/T_carga
        [~, Pm, ~, Wcp] = margin(Lv);
        fprintf('Eje %s: cruce velocidad = %.2f Hz, PM = %.1f deg, BW posicion = %.2f Hz\n', ...
            ejes{k}, Wcp/2/pi, Pm, bandwidth(Tx_ref)/2/pi);
        subplot(2, n_ejes, k);          bode(Tx_ref);  grid on; title(['x/x_{ref} - eje ' ejes{k}]);
        subplot(2, n_ejes, n_ejes + k); bode(Tx_load); grid on; title(['x/T_{carga} - eje ' ejes{k}]);
    end
else
    fprintf('\n(Seccion 8 omitida: requiere Control System Toolbox)\n');
end