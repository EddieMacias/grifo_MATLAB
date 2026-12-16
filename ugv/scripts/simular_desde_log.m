% SIMULAR_DESDE_LOG  Reproduce un recorrido del rover en ugv_planta.slx y lo compara con el log.
%   Le da al modelo los mismos PWM y pulsos de servo que escribió la CPU0, y compara lo que
%   simula con lo que midió el rover (encoders, velocidad, rumbo y GPS).
%   >> startup_grifo
%   >> archivo = 'datos/ejemplos/log_ugv_ejemplo.txt';   % o tu LOG_00xx.TXT de la SD
%   >> simular_desde_log
%   Para un tramo: define t_ini y t_fin (s, tiempo del log) antes de ejecutarlo.

if ~exist('archivo', 'var'), archivo = 'datos/ejemplos/log_ugv_ejemplo.txt'; end
if ~exist('t_ini', 'var'), t_ini = []; end
if ~exist('t_fin', 'var'), t_fin = []; end

[P, p] = parametros_ugv();
log = leer_log_gu(archivo);
fprintf('%s: %d líneas descartadas\n', archivo, log.descartadas);
[u_sim, x0, med] = entradas_desde_log(log, p, t_ini, t_fin);

mdl = 'ugv_planta';
if ~exist([mdl '.slx'], 'file'), crear_modelo_ugv; end
load_system(mdl);
set_param(mdl, 'StopTime', num2str(u_sim.Time(end)));
out = sim(mdl);

S = out.salida_sim;
t = S.Time;
Y = reshape(S.Data, numel(t), []);       % v_izq v_der v omega x y psi delta w_izq w_der
psi_sim = Y(:, 7) * 180 / pi;

% Error RMS de cada magnitud (en la rejilla del log)
e_v  = sqrt(mean((interp1(t, Y(:, 3), med.t) - med.v).^2, 'omitnan'));
e_w  = sqrt(mean((interp1(t, Y(:, 10), med.t) - med.wr).^2, 'omitnan'));
d    = mod(interp1(t, psi_sim, med.t) - med.psi + 180, 360) - 180;
e_ps = sqrt(mean(d.^2, 'omitnan'));
fprintf('Error RMS: v %.3f m/s · rueda der %.2f rad/s · rumbo %.1f°\n', e_v, e_w, e_ps);

figure('Name', ['ugv_planta vs ' archivo], 'Color', 'w');
subplot(2, 2, 1); plot(med.t, med.v, t, Y(:, 3), '--'); grid on;
xlabel('t (s)'); ylabel('m/s'); legend('rover', 'modelo'); title('Velocidad');
subplot(2, 2, 2); plot(med.t, med.wr, t, Y(:, 10), '--', med.t, med.wl, t, Y(:, 9), '--'); grid on;
xlabel('t (s)'); ylabel('rad/s'); legend('der rover', 'der modelo', 'izq rover', 'izq modelo'); title('Ruedas');
subplot(2, 2, 3); plot(med.t, med.psi, t, psi_sim, '--'); grid on;
xlabel('t (s)'); ylabel('°'); legend('rover', 'modelo'); title('Rumbo');
subplot(2, 2, 4); plot(med.este, med.norte, Y(:, 6), Y(:, 5), '--'); axis equal; grid on;
xlabel('Este (m)'); ylabel('Norte (m)'); legend('GPS', 'modelo'); title('Trayectoria');
