function [u_sim, x0, med] = entradas_desde_log(log, p, t_ini, t_fin)
%ENTRADAS_DESDE_LOG  Convierte un log de la SD en entradas para ugv_planta.slx.
%   [u_sim, x0, med] = entradas_desde_log(log, p)          todo el log
%   [u_sim, x0, med] = entradas_desde_log(log, p, 30, 90)  solo de 30 s a 90 s (tiempo del log)
%
%   log = leer_log_gu(...);  p = segunda salida de parametros_ugv().
%   Usa lo que el rover ESCRIBIÓ a los actuadores:
%     PWM de las ruedas : $GURUE u_l, u_r (% con signo) → ‰ (×10), con la compensación
%                         MOTORVNOM de la CPU0 si p.MOTORVNOM > 0
%     Servo             : $GUCTL pwm_servo (µs)
%     Batería           : $GUBAT mv → V
%   y devuelve lo que MIDIÓ (med) para compararlo con la simulación.
%   La rejilla es de 0.01 s (100 Hz); entre muestras del log se mantiene el último valor,
%   como hace la CPU0 con sus salidas.

R = log.RUE;
C = log.CTL;
if nargin < 3 || isempty(t_ini), t_ini = max(R.t(1), C.t(1)); end
if nargin < 4 || isempty(t_fin), t_fin = min(R.t(end), C.t(end)); end
tg = (t_ini:0.01:t_fin)';

if isfield(log, 'BAT') && ~isempty(log.BAT)
    vbat = mantener(log.BAT.t, log.BAT.mv / 1000, tg);
else
    vbat = zeros(size(tg));
end
pwm_l = mantener(R.t, R.u_l * 10, tg);
pwm_r = mantener(R.t, R.u_r * 10, tg);
if p.MOTORVNOM > 0                                    % la CPU0 recorta con V_nom / V_bat
    f = ones(size(tg));
    hay = vbat > 0;
    f(hay) = min(1, p.MOTORVNOM ./ vbat(hay));
    pwm_l = pwm_l .* f;
    pwm_r = pwm_r .* f;
end
servo = mantener(C.t, C.pwm_servo, tg);

U = [pwm_l, pwm_r, servo, zeros(numel(tg), 2), vbat];
u_sim = timeseries(U, tg - tg(1), 'Name', 'u_sim');

% Medidas del rover en la misma rejilla (tiempo desde t_ini)
radio = p.diametro_rueda / 2;
med.t     = tg - tg(1);
med.wl    = mantener(R.t, R.wl, tg);
med.wr    = mantener(R.t, R.wr, tg);
med.v     = mantener(C.t, C.v, tg);
med.psi   = mantener(C.t, C.psi, tg);           % °
med.norte = nan(size(tg));
med.este  = nan(size(tg));
if isfield(log, 'GPS') && ~isempty(log.GPS)
    G = log.GPS(log.GPS.fix >= 3, :);
    if ~isempty(G)
        lat0 = mantener(G.t, G.lat, tg(1));
        lon0 = mantener(G.t, G.lon, tg(1));
        med.norte = (mantener(G.t, G.lat, tg) - lat0) * 111320;
        med.este  = (mantener(G.t, G.lon, tg) - lon0) * 111320 * cosd(lat0);
    end
end

% Estado inicial: velocidad de cada rueda y rumbo medidos; posición en el origen
x0 = [med.wl(1) * radio; med.wr(1) * radio; 0; 0; 0; med.psi(1) * pi / 180];
end

function y = mantener(t, v, tg)
% Retención de orden cero: el último valor del log en cada instante de tg
[t, i] = unique(t);
v = v(i);
y = interp1(t, v, tg, 'previous');
y(tg < t(1))   = v(1);
y(tg > t(end)) = v(end);
end
