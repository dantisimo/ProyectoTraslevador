%% =====================================================================
%  TRANSELEVADOR - EJES X, Y, Z
%  Control en cascada por eje: P de posicion + PI de velocidad
%  Par = K_m * corriente, respuesta instantanea. Se simula sin y con
%  prealimentacion de velocidad (comparacion en la seccion 10).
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

%% 1. MECANICA Y MOTORREDUCTORES  ========================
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

factor_sobrecarga = 2.0;   % par maximo = factor * par nominal
usar_saturacion   = true;

%% 2. CONSIGNA ==============================
pos_f = [10    12   -1  ];   % posicion de destino [m] (se parte de 0)
v_max = [0.5   0.5   0.2];   % velocidad maxima [m/s]
a_max = [0.1   0.5   0.5];   % aceleracion [m/s^2]

t_0        = 1;   % espera antes de arrancar y al final [s]
t_espera   = 0.5;   % espera entre XY y Z [s]
t_espera_Z = 2;     % pausa entre salida y regreso de Z (recogida) [s]

dt = 1e-3;          % paso de simulacion [s]

%% 3. ESPECIFICACIONES DEL CONTROL =====================================
f_vel = [5     5     5   ];   % cruce del lazo de velocidad [Hz]
n_pos = [4     4     4   ];   % w_c,pos = w_c,vel / n_pos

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

% Tabla para consultar en la ventana de comandos
Tabla_J = array2table(J_red, 'VariableNames', ejes, 'RowNames', {'vacio', 'cargado'});

%% 5. GANANCIAS DE LOS CONTROLADORES ===================================
% PI de velocidad: i_ref = Kv*e_w + Ki*int(e_w)   ;   P de posicion: w_ref = Kp*e_theta
w_c   = 2*pi*f_vel;                   % cruce del lazo de velocidad [rad/s]
J_dis = J_red(estado.cargado, :);     % se sintoniza con el pale (peor caso)

% X y Z: P de velocidad (cruce en w_c). La parte integral queda en 0.
Kv_man = J_dis.*w_c./K_m;             % [A s/rad]
Ki_man = [0     0     0   ];          % [A/rad]

% Y: PI con polo doble (zeta = 1) y cruce en w_c
a = w_c(2)/2*sqrt(sqrt(5) - 2);       % cero del PI [rad/s]
Kv_man(2) = 4*J_dis(2)*a/K_m(2);
Ki_man(2) = Kv_man(2)*a;

Kp_man = w_c./n_pos;                  % [1/s]

fprintf('=== Motorreductores y controladores ===\n');
fprintf('Eje | J_red vacio | J_red cargado | T_nom  | T_max  |   Kv     |   Ki     |  Kp\n');
for k = 1:n_ejes
    fprintf(' %s  |  %8.5f   |   %8.5f    | %6.2f | %6.2f | %8.4f | %8.4f | %5.2f\n', ...
        ejes{k}, J_red(1,k), J_red(2,k), T_nom(k), T_max(k), Kv_man(k), Ki_man(k), Kp_man(k));
end
disp(' '); disp('Inercia reducida J_red [kg m^2] (filas: vacio / cargado):'); disp(Tabla_J);

%% 6. CONSIGNA: TIEMPOS DE CADA MOVIMIENTO =============================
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

% Senales de referencia: aceleracion por escalones -> velocidad -> posicion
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

%% 7. SIMULACION: CASCADA P (posicion) + PI (velocidad) POR EJE ========
%  metodo 1: sin prealimentacion   -> resultados en X, V, T, E
%  metodo 2: con prealimentacion de velocidad (w_set = Kp*e_theta + w_ref)
%            -> resultados en X_ff, V_ff, T_ff, E_ff
fila_J = 1 + (t >= t_carga);                   % fila de J_red: 1 antes de recoger, 2 despues
Xm = zeros(N, n_ejes, 2);  Vm = Xm;  Tm = Xm;

for metodo = 1:2
    usar_ff = (metodo == 2);
    for k = 1:n_ejes
        th_ref = x_ref(:,k)/rho(k);            % referencia de posicion en coordenadas del motor
        w_ref  = v_ref(:,k)/rho(k);            % referencia de velocidad (prealimentacion)
        th = 0; w = 0; integ = 0;
        for n = 1:N
            % Inercia y gravedad actuales: se leen de las matrices 2x3 (fila 1 vacio, fila 2 cargado)
            J_act = J_red(fila_J(n), k);       % inercia segun haya o no pale
            T_g   = T_grav(fila_J(n), k);      % par de gravedad reducido

            % Lazo de posicion (P) + prealimentacion de velocidad (solo metodo 2)
            w_set = Kp_man(k)*(th_ref(n) - th) + usar_ff*w_ref(n);
            % Lazo de velocidad (PI) -> corriente -> par
            e_w   = w_set - w;
            integ_new = integ + e_w*dt;
            T_cmd = K_m(k)*(Kv_man(k)*e_w + Ki_man(k)*integ_new);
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

            Xm(n,k,metodo) = rho(k)*th;  Vm(n,k,metodo) = rho(k)*w;  Tm(n,k,metodo) = T_cmd;
        end
    end
end
X    = Xm(:,:,1);  V    = Vm(:,:,1);  T    = Tm(:,:,1);
X_ff = Xm(:,:,2);  V_ff = Vm(:,:,2);  T_ff = Tm(:,:,2);
E    = x_ref - X;                               % error de seguimiento sin prealimentacion [m]
E_ff = x_ref - X_ff;                            % error de seguimiento con prealimentacion [m]

%% 8. RESULTADOS =======================================================
fprintf('\n=== Resultados ===\n');
fprintf('Eje | err max [mm] | err final [mm] | par max [N m] (nominal)\n');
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

% --- Graficas: una figura por eje (figuras 1, 2, 3) ---
etiq = {'Posición (m)', 'Error (mm)', 'Velocidad (m/s)', 'Par motor (N m)'};
for k = 1:n_ejes
    figure(k);
    set(gcf, 'Name', ['Eje ' ejes{k} ' - cascada P + PI'], 'Color', 'w');
    datos = {[x_ref(:,k) X(:,k)], 1e3*E(:,k), [v_ref(:,k) V(:,k)], T(:,k)};
    for fila = 1:4
        subplot(4, 1, fila); hold on; grid on;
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
        ylabel(etiq{fila});
        if fila == 1, title(['Eje ' ejes{k}]); legend('Consigna', 'Real', 'Location', 'best'); end
        if fila == 4, xlabel('Tiempo (s)'); end
    end
end

%% 9. DIAGRAMAS DE BODE (J con pale) ===================================
%  Figuras 4-6: lazo de velocidad (verificacion de los 5 Hz)
%  Figuras 7-9: lazo de posicion y rechazo de perturbacion
if exist('tf','file') == 2 || exist('tf','builtin') == 5
    s = tf('s');
    fprintf('\n=== Verificacion en frecuencia (J con pale) ===\n');
    for k = 1:n_ejes
        G  = K_m(k)/(J_dis(k)*s);                  % omega / i
        Cv = Kv_man(k) + Ki_man(k)/s;              % PI de velocidad
        Lv = Cv*G;                                 % lazo abierto de velocidad
        Tv = feedback(Lv, 1);                      % lazo cerrado omega/omega_ref
        Tx_ref  = minreal(feedback(Kp_man(k)*Tv/s, 1));             % x/x_ref
        Tx_load = minreal(-rho(k)*s/(J_dis(k)*s^3 + K_m(k)*Kv_man(k)*s^2 + ...
                  K_m(k)*(Ki_man(k) + Kv_man(k)*Kp_man(k))*s + K_m(k)*Ki_man(k)*Kp_man(k)));  % x/T_carga

        [~, Pm, ~, Wcp] = margin(Lv);
        [mag, fase]     = bode(Tv, w_c(k));        % respuesta del lazo cerrado a f_vel
        fprintf(['Eje %s: cruce vel. = %.2f Hz | PM = %.1f deg | BW vel. = %.2f Hz | ' ...
                 'T_v(%g Hz) = %.2f dB, %.0f deg | BW pos. = %.2f Hz\n'], ...
            ejes{k}, Wcp/2/pi, Pm, bandwidth(Tv)/2/pi, f_vel(k), 20*log10(mag), fase, ...
            bandwidth(Tx_ref)/2/pi);

        % ---- Lazo de velocidad: figura 2x2 (izq. L_v, der. T_v), todo en Hz ----
        figure(n_ejes + k);
        set(gcf, 'Name', ['Eje ' ejes{k} ' - lazo de velocidad'], 'Color', 'w');

        f_vec = logspace(-1, 2, 600);                           % 0.1 a 100 Hz

        % Datos de L_v (lazo abierto)
        [magL, faseL] = bode(Lv, 2*pi*f_vec);
        magL    = 20*log10(squeeze(magL));
        faseL   = squeeze(faseL);
        f_cp    = Wcp/2/pi;                                     % cruce de ganancia [Hz]
        fase_cp = -180 + Pm;                                    % fase en el cruce

        % Datos de T_v (lazo cerrado)
        [magT, faseT] = bode(Tv, 2*pi*f_vec);
        magT  = 20*log10(squeeze(magT));
        faseT = squeeze(faseT);
        f_bw  = bandwidth(Tv)/2/pi;                             % ancho de banda [Hz]

        % L_v: magnitud
        subplot(2, 2, 1); hold on; grid on;
        semilogx(f_vec, magL, 'LineWidth', 1.3);
        xline(f_vel(k), 'r--', sprintf('%g Hz', f_vel(k)), 'LabelVerticalAlignment', 'bottom');
        yline(0, 'k:', '0 dB');
        plot(f_cp, 0, 'ko', 'MarkerFaceColor', 'k');
        if Ki_man(k) ~= 0                                       % cero del PI (solo eje Y)
            xline(Ki_man(k)/Kv_man(k)/2/pi, 'm:', 'cero PI', 'LabelVerticalAlignment', 'bottom');
        end
        set(gca, 'XScale', 'log');  xlim([f_vec(1) f_vec(end)]);
        ylabel('Magnitud (dB)');
        title(sprintf('L_v - eje %s  (cruce = %.2f Hz)', ejes{k}, f_cp));

        % L_v: fase y margen de fase
        subplot(2, 2, 3); hold on; grid on;
        semilogx(f_vec, faseL, 'LineWidth', 1.3);
        xline(f_vel(k), 'r--');
        yline(-180, 'k:', '-180°');
        plot([f_cp f_cp], [-180 fase_cp], 'g-', 'LineWidth', 2);    % margen de fase
        plot(f_cp, fase_cp, 'ko', 'MarkerFaceColor', 'k');
        text(f_cp*1.15, (fase_cp - 180)/2, sprintf('PM = %.1f°', Pm));
        set(gca, 'XScale', 'log');  xlim([f_vec(1) f_vec(end)]);  ylim([-200 -60]);
        ylabel('Fase (deg)');  xlabel('Frecuencia (Hz)');

        % T_v: magnitud y ancho de banda
        subplot(2, 2, 2); hold on; grid on;
        semilogx(f_vec, magT, 'LineWidth', 1.3);
        xline(f_vel(k), 'r--', sprintf('%g Hz', f_vel(k)), 'LabelVerticalAlignment', 'bottom');
        yline(-3, 'k:', '-3 dB');
        plot(f_bw, -3, 'ko', 'MarkerFaceColor', 'k');                  % ancho de banda real
        plot(f_vel(k), 20*log10(mag), 'rs', 'MarkerFaceColor', 'r');   % respuesta a 5 Hz
        set(gca, 'XScale', 'log');  xlim([f_vec(1) f_vec(end)]);
        ylabel('Magnitud (dB)');
        title(sprintf('\\omega/\\omega_{ref} - eje %s  (BW = %.2f Hz)', ejes{k}, f_bw));
        legend('|T_v|', '', '', sprintf('BW = %.2f Hz', f_bw), ...
               sprintf('%.2f dB a %g Hz', 20*log10(mag), f_vel(k)), 'Location', 'southwest');

        % T_v: fase
        subplot(2, 2, 4); hold on; grid on;
        semilogx(f_vec, faseT, 'LineWidth', 1.3);
        xline(f_vel(k), 'r--');
        plot(f_vel(k), fase, 'rs', 'MarkerFaceColor', 'r');
        set(gca, 'XScale', 'log');  xlim([f_vec(1) f_vec(end)]);
        ylabel('Fase (deg)');  xlabel('Frecuencia (Hz)');

        % Lazo de posicion y perturbacion
        figure(2*n_ejes + k);
        set(gcf, 'Name', ['Eje ' ejes{k} ' - lazo de posicion'], 'Color', 'w');
        subplot(1, 2, 1); bode(Tx_ref);  grid on; title(['x/x_{ref} - eje ' ejes{k}]);
        subplot(1, 2, 2); bode(Tx_load); grid on; title(['x/T_{carga} - eje ' ejes{k}]);
    end
else
    fprintf('\n(Seccion 9 omitida: requiere Control System Toolbox)\n');
end

%% 10. COMPARACION: SIN / CON PREALIMENTACION DE VELOCIDAD ============
%  Figuras 10-12: una por eje (posicion, error y par)
e_max    = 1e3*max(abs(E));                     % error maximo sin prealimentacion [mm]
e_max_ff = 1e3*max(abs(E_ff));                  % error maximo con prealimentacion [mm]
carrera  = 1e3*abs(pos_f);                      % recorrido de cada eje [mm]

fprintf('\n=== Comparacion: sin / con prealimentacion de velocidad ===\n');
fprintf('Eje | e_max sin FF [mm] (%% carrera) | e_max con FF [mm] (%% carrera) | reduccion\n');
for k = 1:n_ejes
    fprintf(' %s  |   %8.3f  (%6.3f %%)       |   %8.3f  (%6.3f %%)       |  %5.1f %%\n', ejes{k}, ...
        e_max(k), 100*e_max(k)/carrera(k), e_max_ff(k), 100*e_max_ff(k)/carrera(k), ...
        100*(1 - e_max_ff(k)/e_max(k)));
end

fprintf('\nEje | par pico sin FF [N m] | par pico con FF [N m] | aumento | T_nom  | T_max\n');
for k = 1:n_ejes
    Tp = max(abs(T(:,k)));  Tp_ff = max(abs(T_ff(:,k)));
    fprintf(' %s  |       %8.2f        |       %8.2f        | %5.1f %% | %6.2f | %6.2f\n', ejes{k}, ...
        Tp, Tp_ff, 100*(Tp_ff/Tp - 1), T_nom(k), T_max(k));
end

for k = 1:n_ejes
    figure(3*n_ejes + k);
    set(gcf, 'Name', ['Eje ' ejes{k} ' - comparacion de prealimentacion'], 'Color', 'w');

    subplot(3, 1, 1); hold on; grid on;
    plot(t, x_ref(:,k), 'k--', 'LineWidth', 1.0);
    plot(t, X(:,k),     'LineWidth', 1.3);
    plot(t, X_ff(:,k),  'LineWidth', 1.3);
    xline(t_carga, 'm-', 'HandleVisibility', 'off');
    xlim([0 t_final]);  ylabel('Posición (m)');
    title(['Eje ' ejes{k} ': cascada sin y con prealimentación de velocidad']);
    legend('Consigna', 'Sin prealimentación', 'Con prealimentación', 'Location', 'best');

    subplot(3, 1, 2); hold on; grid on;
    plot(t, 1e3*E(:,k),    'LineWidth', 1.3);
    plot(t, 1e3*E_ff(:,k), 'LineWidth', 1.3);
    yline(1, 'r:', 'HandleVisibility', 'off');  yline(-1, 'r:', 'HandleVisibility', 'off');
    xline(t_carga, 'm-', 'HandleVisibility', 'off');
    xlim([0 t_final]);  ylabel('Error (mm)');
    legend(sprintf('Sin prealimentación: e_{max} = %.2f mm', e_max(k)), ...
           sprintf('Con prealimentación: e_{max} = %.2f mm', e_max_ff(k)), ...
           'Location', 'best');

    subplot(3, 1, 3); hold on; grid on;
    plot(t, T(:,k),    'LineWidth', 1.3);
    plot(t, T_ff(:,k), 'LineWidth', 1.3);
    yline( T_max(k), 'r:', 'HandleVisibility', 'off');  yline(-T_max(k), 'r:', 'HandleVisibility', 'off');
    yline( T_nom(k), 'k:', 'HandleVisibility', 'off');  yline(-T_nom(k), 'k:', 'HandleVisibility', 'off');
    xline(t_carga, 'm-', 'HandleVisibility', 'off');
    xlim([0 t_final]);  ylabel('Par motor (N m)');  xlabel('Tiempo (s)');
    legend(sprintf('Sin prealimentación: pico = %.2f N m', max(abs(T(:,k)))), ...
           sprintf('Con prealimentación: pico = %.2f N m', max(abs(T_ff(:,k)))), ...
           'Location', 'best');
end
%% 11. ERROR DE POSICION AL INICIAR LA RUTINA EN Z =====================
%  Instantes: inicio de la salida de Z (t_0 de 'salida') y, por completitud,
%  inicio del regreso de Z (t_0 de 'regreso'). Sin y con prealimentacion.
fases_Z = {'salida', 'regreso'};

fprintf('\n=== Error de posicion al iniciar cada movimiento de Z ===\n');
fprintf('Fase Z   |  t [s]  | Metodo  | e_X [mm] | e_Y [mm] | e_Z [mm] | |e_XY| [mm]\n');
for c = 1:numel(fases_Z)
    tZ = tiempos.Z.(fases_Z{c})(1);              % instante en que arranca Z
    nZ = find(t >= tZ, 1);
    for metodo = 1:2
        if metodo == 1, Em = E; nombre = 'sin FF'; else, Em = E_ff; nombre = 'con FF'; end
        e  = 1e3*Em(nZ, :);                      % error de los tres ejes [mm]
        fprintf('%-8s | %7.2f | %-7s | %8.3f | %8.3f | %8.3f | %8.3f\n', ...
            fases_Z{c}, t(nZ), nombre, e(1), e(2), e(3), norm(e(1:2)));
    end
end