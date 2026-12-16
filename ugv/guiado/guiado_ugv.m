function [ref, g] = guiado_ugv(pos, psi, WP, n_wp, g, cfg, dt)
%GUIADO_UGV  Un paso (10 ms) del guiado en AUTO: persecución pura sobre los tramos de la misión.
%#codegen
%   Misma lógica que GRIFO_Zynq/sdk/src/cpu0/guiado_cpu0.c (ICD 10.4), en metros locales:
%   pos    [norte; este] del UGV, m (en el UGV: GPS respecto de Home)
%   psi    rumbo, ° (0 = norte, horario; en el UGV: el fusionado)
%   WP     misión (N×3): [norte este radio_llegada] en m; WP(1,:) es Home / el punto de salida.
%          radio_llegada = 0 → RADIOWP
%   n_wp   número de waypoints válidos de WP
%   g      estado del guiado (4×1): [k (tramo WP(k-1)→WP(k)); v_ant; completa; delta_est].
%          Al empezar [2; 0; 0; 0]
%   cfg    [VELMAX RADIORUEDA BATALLA VIA ACELMAX FRENADOMAX ANGULOMAX LOOKAHEAD VELCRUCERO
%           RADIOWP DIFERENCIAL VELSERVO]   (ver config_guiado.m)
%   ref    [v_ref; wl_ref; wr_ref; delta_ref; psi_ref; xte; dist_wp; kappa; wp_actual; completa]
%          v_ref m/s · wl/wr_ref rad/s · delta_ref y psi_ref ° · xte m (+ = a la derecha del tramo)
%          dist_wp m · kappa 1/m · wp_actual (índice de MATLAB, 1 = Home) · completa 0/1
%   Llega a un waypoint dentro de su radio o al pasarlo de largo; tras el último, se para.
%   Diferencial electrónico (DIFERENCIAL = 1): en las curvas sube la rueda exterior y baja la
%   interior, k = VIA·tan(δ)/(2·BATALLA). Usa el δ que el servo ya alcanzó (estimado con
%   VELSERVO), no el pedido, para no adelantarse al servo (ICD 10.4).

vmax = cfg(1);  radio_r = cfg(2);  L = max(cfg(3), 0.01);  via = cfg(4);
acel = cfg(5);  frenado = cfg(6);  ang_max = cfg(7);  Ld = max(cfg(8), 0.2);
v_cru = cfg(9); radio_def = cfg(10); diferencial = cfg(11) >= 0.5;  vel_servo = cfg(12);

k = round(g(1));  v_ant = g(2);  completa = g(3) >= 0.5;  delta_est = g(4);
v_obj = 0;  delta = 0;  kappa = 0;  psi_ref = psi;  xte = 0;  dist = 0;

if ~completa && n_wp >= 2
    if k < 2, k = 2; end
    while k <= n_wp
        a = WP(k - 1, 1:2)';  b = WP(k, 1:2)';
        rad = WP(k, 3);  if rad <= 0, rad = radio_def; end
        [llego, v_obj, delta, kappa, psi_ref, xte, dist] = perseguir(a, b, pos, psi, rad, ...
            k == n_wp, Ld, L, v_cru, frenado);
        if ~llego, break; end
        k = k + 1;                                   % alcanzado: el siguiente tramo
    end
    if k > n_wp                                      % misión completa
        k = n_wp;  completa = true;
        v_obj = 0;  delta = 0;  kappa = 0;  psi_ref = psi;
    end
end

% Rampa de velocidad (ACELMAX al acelerar, FRENADOMAX al frenar)
v_obj = min(max(v_obj, -vmax), vmax);
if abs(v_obj) > abs(v_ant) || v_obj * v_ant < 0
    v = v_ant + min(max(v_obj - v_ant, -acel * dt), acel * dt);
else
    v = v_ant + min(max(v_obj - v_ant, -frenado * dt), frenado * dt);
end

% Dirección y diferencial electrónico (δ > 0 a la derecha: la izquierda es la exterior)
delta = min(max(delta, -ang_max), ang_max);
delta_est = delta_est + min(max(delta - delta_est, -vel_servo * dt), vel_servo * dt);
kd = 0;
if diferencial, kd = via * tand(delta_est) / (2 * L); end
vl = v * (1 + kd);  vr = v * (1 - kd);
m = max(abs(vl), abs(vr));
if m > vmax, vl = vl * vmax / m;  vr = vr * vmax / m; end

g = [k; v; double(completa); delta_est];
ref = [v; vl / radio_r; vr / radio_r; delta; psi_ref; xte; dist; kappa; k; double(completa)];
end

% -----------------------------------------------------------------------------------------
function [llego, v, delta, kappa, psi_ref, xte, dist] = perseguir(a, b, p, psi, radio, ultimo, Ld, L, v_cru, frenado)
% Persigue el tramo a → b desde p (todo en [norte; este]). llego = 1 si ya alcanzó b.
d = b - a;  q = p - a;
largo = norm(d);
dist = norm(b - p);
v = 0;  delta = 0;  kappa = 0;  psi_ref = psi;  xte = 0;
if largo < 0.01
    t = [0; 0];  s = 0;
else
    t = d / largo;                         % dirección del tramo
    s = q' * t;                            % avance sobre el tramo
    xte = -(q(1) * t(2) - q(2) * t(1));    % + = a la derecha del tramo
end
llego = dist <= radio || (largo >= 0.01 && s >= largo);
if llego, return; end

% Punto objetivo: Ld metros por delante de la proyección, sin pasar de b
if largo < 0.01 || dist <= Ld
    obj = d;
else
    obj = t * min(max(s + Ld, 0), largo);
end
r = obj - q;
psi_ref = mod(atan2d(r(2), r(1)), 360);
alfa = mod(psi_ref - psi + 180, 360) - 180;
kappa = 2 * sind(alfa) / Ld;               % persecución pura
delta = atand(L * kappa);

v = v_cru;
if ultimo                                  % frenar para parar dentro del radio
    v = min(v, sqrt(2 * frenado * 0.5 * dist));
    v = max(v, 0.2);
end
end
