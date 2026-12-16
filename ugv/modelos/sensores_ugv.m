function [med, s] = sensores_ugv(x, P, cfg_s, origen, s, dt)
%SENSORES_UGV  Lo que miden los sensores del UGV a partir del estado de la planta, con sus errores.
%#codegen
%   x       estado de la planta [v_izq v_der delta norte este psi] (modelo_rover)
%   P       parámetros (parametros_ugv.m)
%   cfg_s   errores de los sensores (config_sensores.m)
%   origen  WP0 = [lat lon alt]: la planta arranca ahí (norte = este = 0)
%   s       estado (212×1): sensores_estado0(cfg_s) al empezar
%   med     medidas (12×1):
%           1 wl, 2 wr   velocidad de las ruedas, rad/s (encoders, cuantizados a 100 Hz)
%           3 lat, 4 lon última época del GPS, grados (a GPS_HZ, con retardo y error)
%           5 vel        velocidad sobre el suelo del GPS, m/s
%           6 cog        rumbo de avance del GPS, ° 0..360 (-1 si va despacio)
%           7 nueva      1 en el tick en que llega una época nueva
%           8 gz         giróscopo z, °/s (+ = giro horario, a la derecha), con sesgo y ruido
%           9..12        la verdad (solo simulación): lat, lon, psi (°), v (m/s)
%   El GPS lleva un error lento (Gauss-Markov: GPS_SIGMA, GPS_TAU) más ruido en cada época; la
%   velocidad lleva ruido por eje, y el cog sale de ella (como en el receptor). Entre
%   GPS_CORTE_INI y GPS_CORTE_FIN no llegan épocas (corte de GPS). Con IDEAL = 1 todo es
%   perfecto y a 100 Hz.

NB = 50;
ideal = cfg_s(1) >= 0.5;  cpv = cfg_s(2);
semilla = s(1);  psi_prev = s(2);  en = s(3:4);  cont = s(5);  primero = s(6) >= 0.5;
gps = s(7:10);  idx = round(s(11));
buf = reshape(s(13:12 + 4 * NB), 4, NB);

% Verdad
radio = P(11) / 2;
v = (x(1) + x(2)) / 2;  psi = x(6);
vn = v * cos(psi);  ve = v * sin(psi);
lla = ne_a_lla(origen, x(4), x(5));
if primero
    psi_prev = psi;
    for i = 1:NB, buf(:, i) = [x(4); x(5); vn; ve]; end
    idx = 1;
end

% Encoders
w = x(1:2) / radio;
if cpv > 0
    q = 2 * pi / (cpv * dt);
    w = round(w / q) * q;
end

% Giróscopo z (°/s, + a la derecha)
gz = mod(psi - psi_prev + pi, 2 * pi) - pi;
gz = gz / dt * 180 / pi;
if ~ideal
    [z, semilla] = randn_grifo(semilla);
    gz = gz + cfg_s(10) + cfg_s(11) * z;
end

% GPS: historial para el retardo
idx = mod(idx, NB) + 1;
buf(:, idx) = [x(4); x(5); vn; ve];
nueva = 0;
if ideal
    gps = [lla(1); lla(2); abs(v); -1];
    if abs(v) > 0.01, gps(4) = mod(atan2(ve, vn) * 180 / pi, 360); end
    nueva = 1;
else
    nper = max(1, round(1 / (cfg_s(3) * dt)));
    t = cont * dt;
    corte = numel(cfg_s) >= 14 && t >= cfg_s(13) && t < cfg_s(14);
    if mod(cont, nper) == 0 && ~corte
        nueva = 1;
        d = min(max(round(cfg_s(4) / dt), 0), NB - 1);
        j = mod(idx - 1 - d, NB) + 1;                     % muestra de hace "retardo" s
        m = buf(:, j);
        a = exp(-nper * dt / max(cfg_s(6), 0.1));          % error lento (Gauss-Markov)
        for k = 1:2
            [z, semilla] = randn_grifo(semilla);
            en(k) = a * en(k) + cfg_s(5) * sqrt(1 - a * a) * z;
        end
        [z1, semilla] = randn_grifo(semilla);  [z2, semilla] = randn_grifo(semilla);
        pn = m(1) + en(1) + cfg_s(7) * z1;
        pe = m(2) + en(2) + cfg_s(7) * z2;
        [z1, semilla] = randn_grifo(semilla);  [z2, semilla] = randn_grifo(semilla);
        gvn = m(3) + cfg_s(8) * z1;  gve = m(4) + cfg_s(8) * z2;
        p = ne_a_lla(origen, pn, pe);
        vel = sqrt(gvn * gvn + gve * gve);
        cog = -1;
        if vel >= cfg_s(9), cog = mod(atan2(gve, gvn) * 180 / pi, 360); end
        gps = [p(1); p(2); vel; cog];
    end
end
cont = cont + 1;

med = [w; gps; nueva; gz; lla(1); lla(2); mod(psi, 2 * pi) * 180 / pi; v];
s = [semilla; psi; en; cont; 0; gps; idx; 0; buf(:)];
end
