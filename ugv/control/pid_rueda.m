function [u, s] = pid_rueda(ref, med, s, g, dt)
%PID_RUEDA  Un paso del PID del ICD 4.10, a 100 Hz (ruedas; también lo usa pid_direccion.m).
%#codegen
%   [u, s] = pid_rueda(ref, med, s, g, dt)
%   ref, med  velocidad de referencia y medida de la rueda, en m/s
%   s         estado [integral; med_anterior; derivada_filtrada; primero] (4×1).
%             Al empezar: s = [0; 0; 0; 1].
%   g         ganancias [kp ki kd imax omax] (PIDLKP, PIDLKI, PIDLKD, PIDLIMAX, PIDLOMAX)
%   dt        periodo, 0.01 s
%   u         PWM en % con signo (−omax..omax)
%
%   Misma forma que el PID de la pestaña Sintonización de GRIFO (simuladorsintonizacion.cpp),
%   para que las ganancias signifiquen lo mismo:
%     u = Kp·e + Ki·∫e dt + Kd·d(−med)/dt
%   · derivada sobre la MEDIDA (un escalón de consigna no da golpe), filtrada a N = 20 rad/s;
%   · integral limitada a ±imax (anti-windup), salida limitada a ±omax.

kp = g(1); ki = g(2); kd = g(3);
imax = abs(g(4)); omax = abs(g(5));

e = ref - med;
s(1) = min(max(s(1) + ki * e * dt, -imax), imax);

d = 0;
if s(4) == 0
    cruda = -(med - s(2)) / dt;
    alfa  = (20 * dt) / (1 + 20 * dt);
    s(3)  = s(3) + alfa * (cruda - s(3));
    d     = s(3);
end
s(4) = 0;
s(2) = med;

u = min(max(kp * e + s(1) + kd * d, -omax), omax);
end
