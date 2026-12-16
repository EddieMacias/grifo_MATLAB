function [pwm, est, med] = controlador_ruedas(w_ref, w, est, Gl, Gr, radio, cpv, dt)
%CONTROLADOR_RUEDAS  Los dos PID de velocidad de las ruedas, como los llamará la CPU0 cada 10 ms.
%#codegen
%   w_ref  [wl_ref; wr_ref]  referencia de cada rueda, rad/s (guiado_ruedaL/R_ref_out)
%   w      [wl; wr]          velocidad de cada rueda, rad/s (motores.wl, motores.wr)
%   est    estado de los dos PID (8×1): [izquierda (4); derecha (4)], ver pid_rueda.m
%   Gl,Gr  ganancias [kp ki kd imax omax] de cada rueda
%   radio  radio de la rueda, m
%   cpv    cuentas del encoder por vuelta de RUEDA; 0 = sin cuantizar
%   pwm    [control_ruedaL_pwm_out; control_ruedaR_pwm_out], % con signo
%   med    la velocidad que "ve" el controlador, rad/s (cuantizada si cpv > 0)
%
%   El PID trabaja en m/s de la rueda (rad/s × radio), como el de GRIFO: así PIDLKP = 60
%   significa "60 % de PWM por cada m/s de error", igual en GRIFO, en Simulink y en la Zynq.

med = w;
if cpv > 0
    % Aproximación del encoder: a 100 Hz solo se ven cuentas enteras en cada periodo
    q = 2 * pi / (cpv * dt);                 % rad/s por cuenta
    med = round(w / q) * q;
end

pwm = zeros(2, 1);
[pwm(1), sl] = pid_rueda(w_ref(1) * radio, med(1) * radio, est(1:4), Gl, dt);
[pwm(2), sr] = pid_rueda(w_ref(2) * radio, med(2) * radio, est(5:8), Gr, dt);
est = [sl; sr];
end
