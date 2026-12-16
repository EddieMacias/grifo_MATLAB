function [pwm, servo, est, mon, fin] = controlador_auto(x, est, WP, n_wp, cfg, Gl, Gr, P, cpv, dt)
%CONTROLADOR_AUTO  Lo que hará la CPU0 cada 10 ms en AUTO (ICD 10.4, cadena de control):
%   guiado (persecución pura) → referencias de rueda y δ_ref → PID de las ruedas; servo con δ_ref.
%#codegen
%   x     estado de la planta [v_izq v_der delta norte este psi] (encoders, IMU y GPS)
%   est   estado (11×1): [PID rueda izq (4); PID rueda der (4); guiado (3)]
%         Al empezar: [0;0;0;1; 0;0;0;1; 2;0;0]
%   WP, n_wp  misión (mision_ejemplo.m);  cfg  configuración (config_guiado.m)
%   Gl, Gr    ganancias de las ruedas;  P  parámetros de la planta;  cpv  encoder
%   pwm   PWM de cada rueda, %;  servo  µs
%   mon   [v_ref v psi_ref psi delta_ref delta_real xte dist_wp wp_actual completa]
%   fin   1 cuando la misión está completa y el UGV parado (para la simulación)
%
%   En AUTO el PID de dirección no interviene: la persecución pura ya da el ángulo de las
%   ruedas (δ_ref) y va directo al servo. El PID de dirección es para la pestaña Sintonización.

radio = P(11) / 2;
psi = mod(x(6), 2 * pi) * 180 / pi;

[ref, est_g] = guiado_ugv(x(4:5), psi, WP, n_wp, est(9:11), cfg, dt);
[pwm, est_r, ~] = controlador_ruedas(ref(2:3), x(1:2) / radio, est(1:8), Gl, Gr, radio, cpv, dt);
servo = delta_a_servo(ref(4), 1500, max(P(9), 1), abs(P(4)), abs(P(5)));

est = [est_r; est_g];
v = (x(1) + x(2)) / 2;
mon = [ref(1); v; ref(5); psi; ref(4); x(3) * 180 / pi; ref(6); ref(7); ref(9); ref(10)];
fin = double(ref(10) >= 0.5 && abs(v) < 0.02);
end
