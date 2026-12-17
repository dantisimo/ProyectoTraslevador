%% 10. TRAYECTORIA XY: CONSIGNA vs REAL =================================
figure(10); clf;
set(gcf, 'Name', 'Trayectoria XY', 'Color', 'w');

% --- Trayectoria en el plano XY ---
subplot(1, 2, 1); hold on; grid on; axis equal;
plot(x_ref(:,1), x_ref(:,2), 'k--', 'LineWidth', 1.0);
plot(X(:,1),     X(:,2),     'b-',  'LineWidth', 1.3);
plot(0, 0, 'go', 'MarkerFaceColor', 'g');                        % posicion de espera
plot(pos_f(1), pos_f(2), 'rs', 'MarkerFaceColor', 'r');          % punto de recogida
xlabel('X (m)'); ylabel('Y (m)');
title('Trayectoria XY');
legend('Consigna', 'Real', 'Espera (0,0)', ...
       sprintf('Recogida (%g, %g)', pos_f(1), pos_f(2)), 'Location', 'northwest');

% --- Error de seguimiento en el plano (la desviacion no se ve a escala de metros) ---
subplot(1, 2, 2); hold on; grid on; axis equal;
plot(1e3*E(:,1), 1e3*E(:,2), 'b-', 'LineWidth', 1.1);
plot(0, 0, 'k+', 'MarkerSize', 10, 'LineWidth', 1.5);
xlabel('e_X (mm)'); ylabel('e_Y (mm)');
title('Error de seguimiento XY');