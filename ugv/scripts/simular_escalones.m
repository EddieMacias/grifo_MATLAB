% SIMULAR_ESCALONES  Simula ugv_planta.slx con las entradas de prueba (12 s a 100 Hz).
%   >> startup_grifo
%   >> simular_escalones

[P, p] = parametros_ugv();
u_sim = entradas_escalones();
x0 = zeros(6, 1);

mdl = 'ugv_planta';
if ~exist([mdl '.slx'], 'file'), crear_modelo_ugv; end
load_system(mdl);
set_param(mdl, 'StopTime', num2str(u_sim.Time(end)));
out = sim(mdl);

S = out.salida_sim;
t = S.Time;
Y = reshape(S.Data, numel(t), []);       % columnas: v_izq v_der v omega x y psi delta w_izq w_der

fprintf('Velocidad a 600 ‰: %.3f m/s · ángulo con 1700 µs: %.1f° · marcha atrás: %.3f m/s\n', ...
        Y(find(t >= 1.95, 1), 3), Y(find(t >= 4.95, 1), 8) * 180 / pi, Y(find(t >= 9.95, 1), 3));

figure('Name', 'ugv_planta · escalones', 'Color', 'w');
subplot(2, 2, 1); plot(t, Y(:, 3)); grid on; xlabel('t (s)'); ylabel('m/s'); title('Velocidad v');
subplot(2, 2, 2); plot(t, Y(:, 8) * 180 / pi); grid on; xlabel('t (s)'); ylabel('°'); title('\delta (+ derecha)');
subplot(2, 2, 3); plot(t, Y(:, 7) * 180 / pi); grid on; xlabel('t (s)'); ylabel('°'); title('Rumbo \psi');
subplot(2, 2, 4); plot(Y(:, 6), Y(:, 5)); axis equal; grid on; xlabel('Este (m)'); ylabel('Norte (m)'); title('Trayectoria');
