%% =====================================================================
%  ANIMACION 3D DEL TRANSELEVADOR (ejes X, Y, Z) Y EXPORTACION A .MP4
%
%  Uso: ejecuta primero TraslevadorXYZ_V4.m (o Consigna_XYZ.m, o tu
%  Simulink) y despues este script. NO hace "clear": usa lo que haya en
%  el workspace.
%
%  Representacion (ejes de la figura):
%    - Eje X  -> el mastil se desplaza a lo largo del rail (horizontal)
%    - Eje Y  -> la cuna sube y baja por el mastil (vertical)
%    - Eje Z  -> la horquilla entra/sale hacia la estanteria (profundidad)
%    - Estela: recorrido de la punta de la horquilla
%    - El pale se recoge cuando la horquilla llega al fondo de su carrera
% =====================================================================
 
%% 0. DATOS DE ENTRADA  ================================================
%  Si los dejas vacios ([]), el script busca solo, por este orden:
%    1) X  (N x 3, posicion real de TraslevadorXYZ_V4.m)   con t
%    2) pos (N x 3, consigna de Consigna_XYZ.m)            con t
%    3) x_ref (N x 3, consigna de TraslevadorXYZ_V4.m)     con t
%  Si vienen de Simulink, asignalos a mano, por ejemplo:
%    t_anim = out.tout;  x_anim = out.x.Data;  y_anim = out.y.Data;  z_anim = out.z.Data;
t_anim = [];     % tiempo [s]          (vector N x 1)
x_anim = [];     % posicion eje X [m]  (vector N x 1)
y_anim = [];     % posicion eje Y [m]  (vector N x 1)
z_anim = [];     % posicion eje Z [m]  (vector N x 1)
 
%% 1. OPCIONES DEL VIDEO  ==============================================
archivo_video = 'Transelevador_3D.mp4';
fps           = 30;      % fotogramas por segundo del video
vel_video     = 4;       % 1 = tiempo real, 4 = cuatro veces mas rapido
guardar_video = true;    % false = solo ver la animacion
vista         = [-60 22];% [azimut elevacion] de la camara
 
%% 2. LECTURA DE LAS VARIABLES  ========================================
if isempty(x_anim)
    if exist('X', 'var') && size(X, 2) == 3 && exist('t', 'var')
        P_anim = X;      fuente = 'X (posicion real)';
    elseif exist('pos', 'var') && size(pos, 2) == 3 && exist('t', 'var')
        P_anim = pos;    fuente = 'pos (consigna)';
    elseif exist('x_ref', 'var') && size(x_ref, 2) == 3 && exist('t', 'var')
        P_anim = x_ref;  fuente = 'x_ref (consigna)';
    else
        error(['No encuentro las trayectorias. Rellena t_anim, x_anim, ' ...
               'y_anim y z_anim en la seccion 0.']);
    end
    t_anim = t;
    x_anim = P_anim(:, 1);  y_anim = P_anim(:, 2);  z_anim = P_anim(:, 3);
else
    fuente = 'variables de la seccion 0';
end
t_anim = t_anim(:);  x_anim = x_anim(:);  y_anim = y_anim(:);  z_anim = z_anim(:);
fprintf('Animacion con %s: %d muestras, %.2f s\n', fuente, numel(t_anim), t_anim(end) - t_anim(1));
 
% Instante de recogida del pale: mitad del tiempo en que Z esta al fondo
[~, i_fondo] = max(abs(z_anim));
z_fondo = z_anim(i_fondo);
en_fondo = find(abs(z_anim - z_fondo) < max(2e-3, 0.002*abs(z_fondo)));
t_recogida = mean(t_anim(en_fondo([1 end])));
fprintf('Recogida del pale en t = %.2f s (x = %.2f, y = %.2f, z = %.2f m)\n', ...
    t_recogida, x_anim(i_fondo), y_anim(i_fondo), z_fondo);
 
%% 3. GEOMETRIA (solo visual, en metros)  ==============================
h_mastil = max(y_anim) + 2;      % altura del mastil
h0_cuna  = 0.6;                  % altura de la cuna cuando y = 0
sz = sign(z_fondo);  if sz == 0, sz = -1; end   % hacia donde sale la horquilla
 
% Caja: esquina minima c = [x prof alt], tamano s = [dx dprof dalt]
V0 = [0 0 0; 1 0 0; 1 1 0; 0 1 0; 0 0 1; 1 0 1; 1 1 1; 0 1 1];
F0 = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
caja = @(c, s) V0 .* repmat(s, 8, 1) + repmat(c, 8, 1);
% Caja centrada en x, con la profundidad y la altura dadas por [min max]
caja_x = @(xc, ancho, prof, alt) caja([xc - ancho/2, prof(1), alt(1)], ...
                                      [ancho, prof(2) - prof(1), alt(2) - alt(1)]);
% Intervalo [min max] ordenado
iv = @(a, b) [min(a, b), max(a, b)];
 
% Elementos que dependen de (x, y, z):  devuelven los vertices
g_base   = @(x, y, z) caja_x(x, 2.0, iv(-sz*0.2, -sz*1.0), [0 0.5]);
g_mastil = @(x, y, z) caja_x(x, 0.35, iv(-sz*0.5, -sz*0.85), [0.5 h_mastil]);
g_techo  = @(x, y, z) caja_x(x, 1.2, iv(-sz*0.2, -sz*1.0), [h_mastil h_mastil + 0.2]);
g_cuna   = @(x, y, z) caja_x(x, 1.3, iv(sz*0.1, -sz*0.5), h0_cuna + y + [0 0.15]);
g_diente1= @(x, y, z) caja_x(x - 0.35, 0.12, iv(z, z - sz*1.0), h0_cuna + y + [0.15 0.22]);
g_diente2= @(x, y, z) caja_x(x + 0.35, 0.12, iv(z, z - sz*1.0), h0_cuna + y + [0.15 0.22]);
g_pale   = @(x, y, z) caja_x(x, 1.2, iv(z + sz*0.05, z - sz*0.95), h0_cuna + y + [0.22 1.0]);
punta    = @(x, y, z) [x, z, h0_cuna + y + 0.2];   % punto que deja la estela
 
%% 4. FIGURA  ==========================================================
fig = figure('Name', 'Transelevador 3D', 'Color', 'w', 'Position', [100 100 1280 720]);
ax = axes('Parent', fig);  hold(ax, 'on');  grid(ax, 'on');  box(ax, 'on');
axis(ax, 'equal');
xlim(ax, [min(x_anim) - 2, max(x_anim) + 2]);
ylim(ax, sort([-sz*1.5, z_fondo + sz*1.5]));
zlim(ax, [0, h_mastil + 0.5]);
view(ax, vista);
xlabel(ax, 'X - rail (m)');  ylabel(ax, 'Z - horquilla (m)');  zlabel(ax, 'Y - altura (m)');
camlight(ax, 'headlight');  lighting(ax, 'gouraud');
 
% Rail en el suelo
x_rail = [min(x_anim) - 1.5, max(x_anim) + 1.5];
patch(ax, 'Vertices', caja([x_rail(1), min(-sz*0.4, -sz*0.8), 0], [diff(x_rail), 0.4, 0.05]), ...
    'Faces', F0, 'FaceColor', [0.4 0.4 0.4], 'EdgeColor', 'none');
% Estanteria de destino (marco de alambre) y marcador de recogida
x_d = x_anim(i_fondo);  y_d = h0_cuna + y_anim(i_fondo);
plot3(ax, x_d + [-0.8 -0.8 0.8 0.8 -0.8], z_fondo*[1 1 1 1 1] - sz*0.1, ...
      y_d + [0 -0.05 -0.05 0 0], 'k-', 'LineWidth', 1.5);
plot3(ax, [x_d - 0.8, x_d - 0.8], [z_fondo z_fondo] - sz*0.1, [0 y_d], 'k:', 'LineWidth', 1);
plot3(ax, [x_d + 0.8, x_d + 0.8], [z_fondo z_fondo] - sz*0.1, [0 y_d], 'k:', 'LineWidth', 1);
plot3(ax, x_d, z_fondo, y_d + 0.2, 'rx', 'MarkerSize', 12, 'LineWidth', 2);
 
% Trayectoria completa (tenue) y estela (se va dibujando)
P_punta = [x_anim, z_anim, h0_cuna + y_anim + 0.2];
plot3(ax, P_punta(:,1), P_punta(:,2), P_punta(:,3), ':', 'Color', [0.7 0.7 0.7]);
h_estela = plot3(ax, NaN, NaN, NaN, '-', 'Color', [0.85 0.2 0.1], 'LineWidth', 2);
 
% Partes moviles
x0 = x_anim(1);  y0 = y_anim(1);  z0 = z_anim(1);
estilo = {'Faces', F0, 'EdgeColor', [0.2 0.2 0.2], 'FaceLighting', 'gouraud'};
h_base    = patch(ax, 'Vertices', g_base(x0, y0, z0),    'FaceColor', [0.95 0.75 0.10], estilo{:});
h_mastil  = patch(ax, 'Vertices', g_mastil(x0, y0, z0),  'FaceColor', [0.95 0.75 0.10], estilo{:});
h_techo   = patch(ax, 'Vertices', g_techo(x0, y0, z0),   'FaceColor', [0.95 0.75 0.10], estilo{:});
h_cuna    = patch(ax, 'Vertices', g_cuna(x0, y0, z0),    'FaceColor', [0.15 0.45 0.80], estilo{:});
h_diente1 = patch(ax, 'Vertices', g_diente1(x0, y0, z0), 'FaceColor', [0.30 0.30 0.30], estilo{:});
h_diente2 = patch(ax, 'Vertices', g_diente2(x0, y0, z0), 'FaceColor', [0.30 0.30 0.30], estilo{:});
% El pale espera en la estanteria hasta la recogida
V_pale_fijo = g_pale(x_anim(i_fondo), y_anim(i_fondo), z_fondo);
h_pale    = patch(ax, 'Vertices', V_pale_fijo, 'FaceColor', [0.65 0.45 0.25], estilo{:});
 
h_tit = title(ax, '');
 
%% 5. ANIMACION Y VIDEO  ===============================================
t_frames = (t_anim(1) : vel_video/fps : t_anim(end))';
if t_frames(end) < t_anim(end), t_frames(end+1) = t_anim(end); end
[t_u, i_u] = unique(t_anim);                       % por si Simulink repite instantes
xf = interp1(t_u, x_anim(i_u), t_frames);
yf = interp1(t_u, y_anim(i_u), t_frames);
zf = interp1(t_u, z_anim(i_u), t_frames);
 
if guardar_video
    try
        vw = VideoWriter(archivo_video, 'MPEG-4');
    catch
        % En Linux MATLAB no trae MPEG-4: se guarda en AVI
        archivo_video = strrep(archivo_video, '.mp4', '.avi');
        vw = VideoWriter(archivo_video, 'Motion JPEG AVI');
        warning('MPEG-4 no disponible en este sistema; se guarda %s', archivo_video);
    end
    vw.FrameRate = fps;
    if isprop(vw, 'Quality'), vw.Quality = 95; end
    open(vw);
end
 
for n = 1:numel(t_frames)
    x = xf(n);  y = yf(n);  z = zf(n);
    set(h_base,    'Vertices', g_base(x, y, z));
    set(h_mastil,  'Vertices', g_mastil(x, y, z));
    set(h_techo,   'Vertices', g_techo(x, y, z));
    set(h_cuna,    'Vertices', g_cuna(x, y, z));
    set(h_diente1, 'Vertices', g_diente1(x, y, z));
    set(h_diente2, 'Vertices', g_diente2(x, y, z));
    if t_frames(n) >= t_recogida
        set(h_pale, 'Vertices', g_pale(x, y, z));      % el pale viaja con la horquilla
    end
    k = find(t_anim <= t_frames(n), 1, 'last');
    set(h_estela, 'XData', P_punta(1:k,1), 'YData', P_punta(1:k,2), 'ZData', P_punta(1:k,3));
    set(h_tit, 'String', sprintf('t = %5.1f s   |   x = %5.2f m   y = %5.2f m   z = %5.2f m   (x%g)', ...
        t_frames(n), x, y, z, vel_video));
    drawnow;
    if guardar_video
        writeVideo(vw, getframe(fig));
    end
end
 
if guardar_video
    close(vw);
    fprintf('Video guardado: %s  (%d fotogramas, %.1f s)\n', ...
        fullfile(pwd, archivo_video), numel(t_frames), numel(t_frames)/fps);
end
 