function [nav, s] = navegacion_ugv(med, P, cfg_n, origen, s, dt)
%NAVEGACION_UGV  Estima la posición, el rumbo y la velocidad del UGV a partir de los sensores.
%#codegen
%   med    medidas de sensores_ugv.m (12×1)
%   P      parámetros (parametros_ugv.m)
%   cfg_n  [MODO FUSTAU FUSVMIN FUSKBIAS EKF_...] (config_navegacion.m)
%   origen WP0 = [lat lon alt]: origen de la Tierra plana del EKF
%   s      estado (42×1): navegacion_estado0() al empezar
%   nav    [wl; wr; lat; lon; psi; v; rumbo_valido; sesgo_gyro]  (lo que usan el guiado y el
%          control: ruedas en rad/s, lat/lon en grados, psi en ° 0..360, v en m/s, sesgo en °/s)
%
%   MODO 0: la verdad (med(9:12)).
%   MODO 1: como la CPU0 hoy (fusion_cpu0.c, ICD 10.2):
%     · posición = la última época del GPS, tal cual (a 5 Hz y con su error)
%     · rumbo: filtro complementario. Cada tick  ψ ← ψ + (gz − sesgo)·dt; en cada época
%       fiable (cog válido, v_gps > FUSVMIN, avanzando, sin girar fuerte): ψ ← ψ + dt/FUSTAU·e
%       y sesgo ← sesgo − FUSKBIAS·e·dt, con e = cog − ψ. Arranca con el cog tras 3 épocas
%       fiables que coinciden (±10°); parado 1 s, el sesgo se ajusta al giróscopo.
%     · velocidad = media de los encoders.
%   MODO 2: EKF (ekf_navegacion.m), en Tierra plana respecto de WP0.

radio = P(11) / 2;
modo = round(cfg_n(1));
v_enc = (med(1) + med(2)) / 2 * radio;
if modo == 0
    nav = [med(1); med(2); med(9); med(10); med(11); med(12); 1; 0];
    return;
end

if modo == 2
    [nav, s] = ekf_navegacion(med, P, cfg_n, origen, s, dt);
    return;
end

tau = max(cfg_n(2), 0.1);  vmin = cfg_n(3);  kbias = cfg_n(4);
psi = s(1);  sesgo = s(2);  ini = s(3) >= 0.5;  nco = s(4);  cog_ant = s(5);  parado = s(6);
gz = med(8);

% Giróscopo
psi = mod(psi + (gz - sesgo) * dt, 360);
if abs(v_enc) < 0.01 && abs(med(1)) < 0.05 && abs(med(2)) < 0.05 && abs(gz) < 5
    parado = parado + 1;
    if parado > 100, sesgo = sesgo + (gz - sesgo) * dt / 5; end
else
    parado = 0;
end

% Época del GPS
if med(7) >= 0.5
    cog = med(6);
    fiable = cog >= 0 && med(5) > vmin && v_enc > 0.1 && abs(gz - sesgo) < 30;
    if ~fiable
        nco = 0;
    elseif ~ini
        if nco > 0 && abs(a180(cog - cog_ant)) > 10, nco = 0; end
        cog_ant = cog;  nco = nco + 1;
        if nco >= 3, psi = cog;  ini = true; end
    else
        de = 0.2;                                  % 5 Hz
        e = a180(cog - psi);
        psi = mod(psi + de / tau * e, 360);
        sesgo = min(max(sesgo - kbias * e * de, -5), 5);
    end
end

s(1:10) = [psi; sesgo; double(ini); nco; cog_ant; parado; med(3); med(4); v_enc; 0];
nav = [med(1); med(2); med(3); med(4); psi; v_enc; double(ini); sesgo];
end

function a = a180(a)
a = mod(a + 180, 360) - 180;
end
