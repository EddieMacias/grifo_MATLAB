function [act, est] = control_ugv(ref, med, est, Gl, Gr, P, dt)
%CONTROL_UGV  El control de la CPU0 (control() en main_cpu0.c), cada 10 ms.
%#codegen
%   ref   salida del guiado (guiado_ugv.m): [v_ref wl_ref wr_ref delta_ref ...]
%   med   medidas (sensores_ugv.m): [wl wr norte este psi v]
%   est   estado de los dos PID (8×1). Al empezar: [0;0;0;1; 0;0;0;1]
%   act   [control_ruedaL_pwm_out; control_ruedaR_pwm_out (%); control_heading_pwm_out (µs)]
%   En AUTO y MANUAL el δ_ref del guiado va directo al servo (ICD 10.4, cadena de control).

radio = P(11) / 2;
[pwm, est, ~] = controlador_ruedas(ref(2:3), med(1:2), est, Gl, Gr, radio, 0, dt);
servo = delta_a_servo(ref(4), 1500, max(P(9), 1), abs(P(4)), abs(P(5)));
act = [pwm; servo];
end
