% SIMULAR_PID_DIRECCION  Simula la prueba de dirección (ugv_pid_direccion.slx) y calcula la
% respuesta a los tres escalones de referencias_direccion.m.
%   >> startup_grifo
%   >> crear_modelo_pid_direccion   % una vez
%   >> simular_pid_direccion
%   Para probar otras ganancias o variables, cámbialas antes, por ejemplo:
%   >> Gd = [1.5 0.2 0.1 10 30];    % los valores anteriores (DIRKI 0.2, DIRIMAX 10°)
%   >> dir_var = 2;                 % lazo de ángulo de ruedas
%   >> P(8) = 40;                   % servo descentrado 40 µs (BIAS mal ajustado)
%   >> simular_pid_direccion

mdl = 'ugv_pid_direccion';
if ~exist('P', 'var') || ~exist('p', 'var'), [P, p] = parametros_ugv(); end
if ~exist('Gd', 'var') || ~exist('dir_var', 'var'), [Gl, Gr, Gd, dir_var] = ganancias_ugv(); end
if ~exist('Gl', 'var') || ~exist('Gr', 'var'), [Gl, Gr] = ganancias_ugv(); end
if ~exist('v_avance', 'var'), v_avance = 1.0; end
ref_dir = referencias_direccion(dir_var, v_avance);
x0 = zeros(6, 1);

load_system(mdl);
out = sim(mdl);
[t, M]  = serie_a_matriz(out.dir_sim);        % [consigna medida delta_pedido servo]
[ts, Y] = serie_a_matriz(out.salida_sim);

nombre_var = {'Rumbo (°)', 'Guiñada (°/s)', 'Ángulo de ruedas (°)'};
nv = nombre_var{dir_var + 1};
a = max(abs(ref_dir.Data(:, 1)));
fprintf('\nDIRVARIABLE = %d (%s) · avance %.1f m/s · BIAS de la planta %g µs\n', dir_var, nv, v_avance, P(8));
fprintf('Ganancias de dirección [kp ki kd imax omax] = [%s]\n', num2str(Gd));
tramos = {2, 8, 0, a, sprintf('de 0 a %+g', a); 8, 14, a, 0, sprintf('de %+g a 0', a); ...
          14, 20, 0, -a, sprintf('de 0 a %+g', -a)};
for i = 1:3
    m = metricas_escalon(t, M(:, 2), tramos{i, 1:4});
    fprintf('%-12s subida %5.2f s · sobreimpulso %5.1f %% · establ. %5.2f s · error final %+6.2f\n', ...
        tramos{i, 5}, m.subida, m.sobreimpulso, m.establecimiento, m.error_final);
end

figure('Name', 'PID de dirección', 'Color', 'w');
subplot(2, 2, 1); plot(t, M(:, 1), 'k--', t, M(:, 2)); grid on;
ylabel(nv); legend('consigna', 'medida'); title('Variable controlada');
subplot(2, 2, 3); plot(t, M(:, 3), '--', ts, Y(:, 8) * 180 / pi); grid on;
ylabel('°'); xlabel('t (s)'); legend('\delta pedido', '\delta real'); title('Ángulo de las ruedas');
subplot(2, 2, 2); plot(t, M(:, 4)); grid on; ylim([950 2050]);
ylabel('µs'); title('Servo');
subplot(2, 2, 4); plot(Y(:, 6), Y(:, 5)); axis equal; grid on;
xlabel('Este (m)'); ylabel('Norte (m)'); title('Trayectoria');
