function med = sensores_ugv(x, P, cpv, dt)
%SENSORES_UGV  Lo que miden los sensores del UGV a partir del estado de la planta.
%#codegen
%   x    estado [v_izq v_der delta norte este psi] (modelo_rover)
%   P    parámetros (parametros_ugv.m);  cpv  cuentas del encoder por vuelta de rueda (0 = exacto)
%   med  [wl; wr; norte; este; psi; v]
%        wl, wr  velocidad de cada rueda, rad/s (encoders, cuantizados a 100 Hz si cpv > 0)
%        norte, este  posición, m (GPS respecto de Home)
%        psi     rumbo, ° 0..360 (fusión IMU + GPS)
%        v       velocidad real, m/s (solo para la simulación)
%   Por ahora el GPS y el rumbo son perfectos y a 100 Hz: aquí se añadirán el GPS a 5 Hz con
%   ruido y el estimador del rumbo.

radio = P(11) / 2;
w = x(1:2) / radio;
if cpv > 0
    q = 2 * pi / (cpv * dt);           % rad/s por cuenta
    w = round(w / q) * q;
end
med = [w; x(4); x(5); mod(x(6), 2 * pi) * 180 / pi; (x(1) + x(2)) / 2];
end
