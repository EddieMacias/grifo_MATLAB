% SIMULAR_PID_RUEDAS  Simula los PID de las ruedas en lazo cerrado (ugv_pid_ruedas.slx) y
% calcula la respuesta a los escalones de referencias_ruedas.m.
%   >> startup_grifo
%   >> crear_modelo_pid_ruedas      % una vez
%   >> simular_pid_ruedas
%   Para probar otras ganancias, cámbialas antes, por ejemplo:
%   >> Gl(4) = 50; Gr(4) = 50;       % PIDLIMAX y PIDRIMAX = 50 % (el valor anterior: no llega a 2 m/s)
%   >> simular_pid_ruedas

mdl = 'ugv_pid_ruedas';
if ~exist('P', 'var') || ~exist('p', 'var'), [P, p] = parametros_ugv(); end
if ~exist('Gl', 'var') || ~exist('Gr', 'var'), [Gl, Gr] = ganancias_ugv(); end
radio = P(11) / 2;
ref_sim = referencias_ruedas(radio);
x0 = zeros(6, 1);

load_system(mdl);
out = sim(mdl);
[t, C] = serie_a_matriz(out.ctrl_sim);        % [wl_ref wr_ref wl wr u_l u_r]
[ts, Y] = serie_a_matriz(out.salida_sim);     % salida de modelo_rover

v_ref = C(:, 1:2) * radio;                    % m/s de rueda
v_med = Y(:, 1:2);                            % velocidad real (sin cuantizar)

fprintf('\nGanancias izq [kp ki kd imax omax] = [%s]\n', num2str(Gl));
fprintf('Ganancias der [kp ki kd imax omax] = [%s]\n', num2str(Gr));
tramos = {1, 5, 0, 1.0, 'de 0 a 1.0 m/s'; 5, 8, 1.0, 2.0, 'de 1.0 a 2.0 m/s'; ...
          8, 11, 2.0, -0.8, 'de 2.0 a -0.8 m/s'};
nombres = {'izquierda', 'derecha'};
for i = 1:size(tramos, 1)
    for r = 1:2
        m = metricas_escalon(ts, v_med(:, r), tramos{i, 1:4});
        fprintf('Rueda %-9s %-18s subida %5.2f s · sobreimpulso %5.1f %% · establ. %5.2f s · error final %+6.3f m/s\n', ...
            nombres{r}, tramos{i, 5}, m.subida, m.sobreimpulso, m.establecimiento, m.error_final);
        if abs(m.error_final) > 0.02 * abs(tramos{i, 4} - tramos{i, 3})
            fprintf('   ⚠ No llega a la consigna: el PWM o la integral están en su límite (omax, imax).\n');
        end
    end
end
fprintf('(El tramo de 2.0 m/s incluye el freno de 1 m/s² en la rueda derecha de 6 a 7 s.)\n');

figure('Name', 'PID de las ruedas', 'Color', 'w');
subplot(3, 1, 1); plot(t, v_ref(:, 1), 'k--', ts, v_med(:, 1)); grid on;
ylabel('m/s'); legend('referencia', 'medida'); title('Rueda izquierda');
subplot(3, 1, 2); plot(t, v_ref(:, 2), 'k--', ts, v_med(:, 2)); grid on;
ylabel('m/s'); legend('referencia', 'medida'); title('Rueda derecha (freno de 6 a 7 s)');
subplot(3, 1, 3); plot(t, C(:, 5:6)); grid on; ylim([-110 110]);
ylabel('%'); xlabel('t (s)'); legend('u_l', 'u_r'); title('PWM');
