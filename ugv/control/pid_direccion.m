function [delta_cmd, s, ref_ap, med_ap] = pid_direccion(ref, med, s, g, dir_var, angulo_max, dt)
%PID_DIRECCION  Un paso del PID de dirección (DIR*, ICD 4.10), a 100 Hz.
%#codegen
%   ref, med    consigna y medida según dir_var (DIRVARIABLE):
%               0 rumbo (°, relativo al de inicio), 1 velocidad de guiñada (°/s),
%               2 ángulo de las ruedas (°)
%   s           estado del PID (4×1), ver pid_rueda.m. Al empezar: [0; 0; 0; 1]
%   g           [kp ki kd imax omax] (DIRKP, DIRKI, DIRKD, DIRIMAX, DIROMAX)
%   angulo_max  ANGULOMAX (°): la salida nunca pasa del tope mecánico
%   delta_cmd   ángulo de rueda pedido al servo, ° (+ = derecha)
%   ref_ap, med_ap  consigna y medida que usó el PID (en rumbo, en −180..180 y sin saltos)
%
%   Misma forma que el PID de la pestaña Sintonización de GRIFO.
%   En rumbo el error es el camino corto (−180..180): de 350° a 10° son +20°, no −340°. La
%   medida se "desenrolla" alrededor de la consigna para que la derivada no salte en 0°/360°.

ref_ap = ref;  med_ap = med;
if dir_var == 0
    e = mod(ref - med + 180, 360) - 180;
    ref_ap = mod(ref + 180, 360) - 180;
    med_ap = ref_ap - e;
end
g2 = g;
g2(5) = min(abs(g(5)), abs(angulo_max));
[delta_cmd, s] = pid_rueda(ref_ap, med_ap, s, g2, dt);
end
