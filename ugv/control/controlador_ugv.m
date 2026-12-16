function [pwm, servo, est, mon] = controlador_ugv(ref, x, est, Gl, Gr, Gd, dir_var, P, cpv, dt)
%CONTROLADOR_UGV  Control del UGV en una prueba de dirección (pestaña Sintonización, ICD 4.10):
%   los PID de las ruedas mantienen la velocidad de avance y el PID de dirección mueve el servo.
%#codegen
%   ref      [consigna de dirección (según dir_var); velocidad de avance (m/s), el 'aux' de GRIFO]
%   x        estado de la planta [v_izq v_der delta x y psi] (lo que medirían encoders e IMU)
%   est      estado de los tres PID (12×1): [rueda izq (4); rueda der (4); dirección (4)]
%   Gl,Gr,Gd ganancias [kp ki kd imax omax];  dir_var  DIRVARIABLE (0, 1 o 2)
%   P        parámetros de parametros_ugv.m;  cpv  cuentas del encoder por vuelta de rueda
%   pwm      PWM de cada rueda, % con signo;  servo  pulso del servo, µs
%   mon      [consigna aplicada; medida; delta pedido (°); servo (µs)], para los scopes
%
%   El servo se calcula con el centro nominal (1500 µs): si la planta tiene BIAS (P(8)), el
%   controlador no lo sabe, como en el UGV real.

radio = P(11) / 2;  L = max(P(6), 0.01);
dmi = abs(P(4));    dmd = abs(P(5));  recorrido = max(P(9), 1);

% Ruedas: las dos a la velocidad de avance
w = x(1:2) / radio;
[pwm, est_r, ~] = controlador_ruedas([ref(2); ref(2)] / radio, w, est(1:8), Gl, Gr, radio, cpv, dt);

% Medida de dirección
delta_real = x(3) * 180 / pi;
v = (x(1) + x(2)) / 2;
if dir_var == 0
    med = mod(x(6), 2 * pi) * 180 / pi;            % rumbo (en el UGV: el fusionado)
elseif dir_var == 1
    med = v / L * tan(x(3)) * 180 / pi;            % guiñada (en el UGV: el giróscopo)
else
    med = delta_real;                              % ángulo de ruedas
end

[delta_cmd, est_d, ref_ap, med_ap] = pid_direccion(ref(1), med, est(9:12), Gd, dir_var, ...
                                                   max(dmi, dmd), dt);
servo = delta_a_servo(delta_cmd, 1500, recorrido, dmi, dmd);

est = [est_r; est_d];
mon = [ref_ap; med_ap; delta_cmd; servo];
end
