% PRUEBA_MODELO_ROVER  Prueba de modelo_rover.m sin Simulink (integración de Euler a 1 kHz).
%   >> startup_grifo
%   >> prueba_modelo_rover
%
% Escenario (12 s):
%   0-2 s   PWM 600 ‰ en las dos ruedas, recto
%   2-5 s   servo a 1700 µs (gira a la derecha)
%   5-6 s   servo al centro
%   6-8 s   PWM 0 y freno de 2 m/s² en las dos ruedas
%   8-10 s  marcha atrás, PWM -400 ‰
%   10-12 s PWM 0, sin freno
% Al final compara la velocidad de régimen con la teórica y dibuja las gráficas.

[P, p] = parametros_ugv();
dt = 0.001;
t  = (0:dt:12)';
n  = numel(t);
x  = zeros(6, 1);                 % [v_izq; v_der; delta; x; y; psi]
S  = zeros(n, 10);
U  = zeros(n, 6);

for k = 1:n
    tk = t(k);
    u = [0; 0; 1500; 0; 0; 0];
    if tk < 6,              u(1:2) = 600;   end
    if tk >= 2 && tk < 5,   u(3)   = 1700;  end
    if tk >= 6 && tk < 8,   u(4:5) = 2.0;   end
    if tk >= 8 && tk < 10,  u(1:2) = -400;  end
    [dx, s] = modelo_rover(u, x, P);
    S(k, :) = s';
    U(k, :) = u';
    x = x + dx * dt;
end

% Comprobaciones
v_teorica = (600 - p.pwm_muerto) / (1000 - p.pwm_muerto) * p.V_MAX;
v_reg     = S(t > 1.9 & t < 2.0, 3);
v_atras   = S(t > 9.9 & t < 10.0, 3);
d_reg     = S(t > 4.9 & t < 5.0, 8) * 180 / pi;
fprintf('Velocidad a 600 ‰: %.3f m/s (teórica %.3f)\n', mean(v_reg), v_teorica);
fprintf('Ángulo con 1700 µs: %.1f° (esperado %.1f°)\n', mean(d_reg), 200 / p.servo_travel_us * p.delta_max_der);
fprintf('Marcha atrás a -400 ‰: %.3f m/s (teórica %.3f)\n', mean(v_atras), ...
        -(400 - p.pwm_muerto) / (1000 - p.pwm_muerto) * p.V_MAX);
fprintf('Posición final: %.2f m norte, %.2f m este, rumbo %.1f°\n', S(end, 5), S(end, 6), S(end, 7) * 180 / pi);

% Gráficas
figure('Name', 'modelo_rover', 'Color', 'w');
subplot(2, 2, 1); plot(t, S(:, 1), t, S(:, 2), '--', t, S(:, 3), 'k'); grid on;
xlabel('t (s)'); ylabel('m/s'); legend('v izq', 'v der', 'v', 'Location', 'best'); title('Velocidad');
subplot(2, 2, 2); plot(t, S(:, 8) * 180 / pi); grid on;
xlabel('t (s)'); ylabel('°'); title('Ángulo de dirección \delta (+ derecha)');
subplot(2, 2, 3); plot(t, S(:, 7) * 180 / pi); grid on;
xlabel('t (s)'); ylabel('°'); title('Rumbo \psi (horario desde el norte)');
subplot(2, 2, 4); plot(S(:, 6), S(:, 5)); axis equal; grid on;
xlabel('Este (m)'); ylabel('Norte (m)'); title('Trayectoria');
