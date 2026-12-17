s     = tf('s');
G_vel = 1/(J_red(2,2)*s);                 % planta del eje Y (con pale, K_m = 1)
L_K   = G_vel*(s + a)/s;                  % lazo abierto dividido entre K
K_sel = Kv_man(2);                        % ganancia elegida: K_v = 4*J*a
p_sel = rlocus(L_K, K_sel);               % polos en lazo cerrado con K_sel
s_ruptura = -2*a;                         % punto de ruptura (polo doble)

figure('Name', 'Lugar de las raices - eje Y', 'Color', 'w');
rlocus(L_K);  hold on;  grid on;

% Punto de ruptura y polos con la ganancia seleccionada
plot(real(p_sel), imag(p_sel), 'rs', 'MarkerSize', 11, 'MarkerFaceColor', 'r');
xline(s_ruptura, 'r:', 'HandleVisibility', 'off');

% Cero del PI
plot(-a, 0, 'mo', 'MarkerSize', 9, 'LineWidth', 1.5);

% Anotaciones
text(s_ruptura, 0.35*a, {sprintf('Polo doble: s = -2a = %.2f rad/s', s_ruptura), ...
     sprintf('K_v = 4 J_{red} a = %.3f', K_sel), '\zeta = 1'}, ...
     'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
     'BackgroundColor', 'w', 'EdgeColor', [0.7 0.7 0.7]);
text(-a, -0.15*a, sprintf('Cero del PI: s = -a = %.2f', -a), ...
     'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', 'Color', 'm');

% Zoom a la zona de interes y ejes con la misma escala (el lugar es un circulo)
axis equal
axis([-4*a 0.5*a -1.5*a 1.5*a]);
title(sprintf('Lugar de las raíces del lazo de velocidad - eje Y (a = %.2f rad/s)', a));
xlabel('Eje real (s^{-1})');  ylabel('Eje imaginario (s^{-1})');

%% FdT del control en cascada posición-velocidad (eje del motor)
% Supuestos: control de par ideal (Tm = Tm*), PI de velocidad Kpw*(s+a)/s,
% P de posición Kpt, planta 1/(J_red*s), par de carga T_L reducido al eje del motor.
clear; clc;

syms s
syms J_red K_pw a K_pt r i_red positive    % i_red: no usar "i" (es la unidad imaginaria)
syms Th Thref TL W Wref Tm                 % señales (transformadas de Laplace)

Cv = K_pw*(s + a)/s;                       % PI de velocidad (cero en s = -a)

eqs = [ Wref == K_pt*(Thref - Th)          % regulador P de posición
        Tm   == Cv*(Wref - W)              % regulador PI de velocidad
        J_red*s*W == Tm - TL               % dinámica reducida al motor
        W    == s*Th ];                    % velocidad = derivada de la posición

sol  = solve(eqs, [Th W Wref Tm]);
Th_s = simplify(sol.Th);

% FdT posición real / posición de referencia  (T_L = 0)
G_ref = simplify(subs(Th_s, TL, 0) / Thref);
% FdT posición real / par de carga  (Theta* = 0)
G_L   = simplify(subs(Th_s, Thref, 0) / TL);

[nR, dR] = numden(G_ref);
[nL, dL] = numden(G_L);
G_ref = collect(nR, s) / collect(dR, s);
G_L   = collect(nL, s) / collect(dL, s);
disp('G_ref = '); pretty(G_ref)
disp('G_L   = '); pretty(G_L)

% En posición lineal x = (r/i_red)*theta:
G_xL = simplify((r/i_red) * G_L);          % X(s)/T_L(s)

% Para copiar al informe:
disp(latex(G_ref))
disp(latex(G_L))

%% Valores numéricos (eje X) y Bode
J_m = 0.0818; m_x = 6600; r_v = 0.15; i_v = 33;
J_v = J_m + m_x*(r_v/i_v)^2;               % J_red [kg m^2]
wc  = 2*pi*5;                              % ancho de banda de velocidad: 5 Hz
Kpw_v = J_v*wc;                            % |L(j wc)| = 1 con L = Kpw/(J s)
Kiw_v = Kpw_v*wc/10;                       % cero del PI una década por debajo
Kpt_v = wc/10;                             % lazo de posición ~10 veces más lento (ajustar)

vals = {J, B, Kpw, Kiw, Kpt};
nums = {J_v, 0, Kpw_v, Kiw_v, Kpt_v};

tf_ref = sym2tf(subs(G_ref, vals, nums), s);
tf_L   = sym2tf(subs(G_L,   vals, nums), s);

figure; bode(tf_ref); grid on; title('\Theta(s)/\Theta^*(s)')
figure; bode(tf_L);   grid on; title('\Theta(s)/T_L(s)')

function G = sym2tf(Gs, s)
    [n, d] = numden(simplify(Gs));
    G = tf(double(sym2poly(n)), double(sym2poly(d)));
end
