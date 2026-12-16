function [ref, g] = guiado_ugv(modo, med, rc, WP, n_wp, home, origen, g, cfg, dt)
%GUIADO_UGV  Un paso (10 ms) del guiado del UGV: MANUAL, HOLD, AUTO y RTL.
%#codegen
%   Misma lógica que guia_tick() en GRIFO_Zynq/sdk/src/cpu0/guiado_cpu0.c (ICD 10.4).
%   Coordenadas: la misión, Home y la posición GPS llegan en lat/lon y se pasan a Tierra plana
%   (x = norte, y = este, en m) respecto de WP0 (origen). La persecución pura trabaja en x, y.
%   modo   0 MANUAL · 1 HOLD · 2 AUTO · 3 RTL   (otro valor = HOLD)
%   med    medidas [wl wr lat lon psi v] (sensores_ugv.m): usa lat, lon (°) y psi (°, 0 = norte)
%   rc     radio [CH1_us CH3_us sentido radio_perdida]
%          CH1 = stick de dirección (1000..2000 µs, 1500 centro), CH3 = acelerador (1000..2000),
%          sentido = CH6 ya decodificado (+1 adelante, 0 neutro, -1 atrás), radio_perdida 0/1
%   WP     misión (N×3): [lat lon radio_llegada], grados y m. El primer tramo es WP(1) → WP(2):
%          WP(1) es el punto de salida (WP0). radio_llegada = 0 → RADIOWP
%   n_wp   número de waypoints válidos de WP
%   home   [lat lon radio_llegada]: destino del RTL (radio 0 → RADIOWP)
%   origen WP0 = [lat lon ...]: origen de la Tierra plana (x = y = 0)
%   g      estado (8×1): [k v_ant mision_completa delta_est modo_ant rtl_x rtl_y home_alcanzado]
%          Al empezar [2; 0; 0; 0; -1; 0; 0; 0]
%   cfg    [VELMAX RADIORUEDA BATALLA VIA ACELMAX FRENADOMAX ANGULOMAX LOOKAHEAD VELCRUCERO
%           RADIOWP DIFERENCIAL VELSERVO LOOKAHEADT]   (config_guiado.m)
%   ref    [v_ref; wl_ref; wr_ref; delta_ref; psi_ref; xte; dist_wp; kappa; wp_actual; completa;
%           fuente_ref; sombra_x; sombra_y]
%          v_ref m/s · wl/wr_ref rad/s · delta_ref y psi_ref ° · xte m (+ = a la derecha del tramo)
%          dist_wp m · kappa 1/m · wp_actual (índice de WP) · completa 0/1 (AUTO: misión
%          completa; RTL: Home alcanzado) · fuente_ref 0 HOLD, 1 guiado, 2 radio
%          sombra_x, sombra_y: el punto que persigue la persecución pura (la "sombra" sobre la
%          ruta), en m respecto de WP0. Sin guiado, la propia posición
%
%   MANUAL: velocidad = sentido · acelerador · VELMAX, sin rampa (manda el piloto), y
%           δ = (CH1 − 1500)/500 · ANGULOMAX. Con la radio perdida, el acelerador vale 0.
%   AUTO:   persecución pura sobre los tramos: persigue una sombra a Ld metros por delante de su
%           proyección sobre la ruta, Ld = max(LOOKAHEAD, |v|·LOOKAHEADT) (con LOOKAHEADT = 0,
%           Ld fijo, como la CPU0). Llega dentro del radio o al pasar de largo; tras
%           el último, se para (en la CPU0 pasa a HOLD).
%   RTL:    al entrar, guarda dónde está y va en línea recta hasta Home; al llegar, se para.
%   Diferencial electrónico (DIFERENCIAL = 1), en todos los modos: k = VIA·tan(δ)/(2·BATALLA)
%   con el δ que el servo ya alcanzó (estimado con VELSERVO).

vmax = cfg(1);  radio_r = cfg(2);  L = max(cfg(3), 0.01);  via = cfg(4);
acel = cfg(5);  frenado = cfg(6);  ang_max = cfg(7);  Ld = max(cfg(8), 0.2);
v_cru = cfg(9); radio_def = cfg(10); diferencial = cfg(11) >= 0.5;  vel_servo = cfg(12);
Ld = max(Ld, abs(g(2)) * max(cfg(13), 0));         % la sombra se aleja con la velocidad

k = round(g(1));  v_ant = g(2);  completa = g(3) >= 0.5;  delta_est = g(4);
modo_ant = round(g(5));  rtl = [g(6) g(7)];  en_home = g(8) >= 0.5;
modo = round(modo);
if modo < 0 || modo > 3, modo = 1; end
pos = lla_a_ne(origen, [med(3) med(4)]);  psi = med(5);   % GPS → Tierra plana (x, y)

% Al cambiar de modo
if modo ~= modo_ant
    if modo == 3, rtl = pos';  en_home = false; end     % RTL: tramo desde donde está
    if modo == 2, completa = false; end                 % AUTO: sigue por el waypoint actual
end

v_obj = 0;  delta = 0;  kappa = 0;  psi_ref = psi;  xte = 0;  dist = 0;  fin = 0;  fuente = 0;
sombra = pos;
switch modo
    case 0                                               % MANUAL
        fuente = 2;
        a = min(max((rc(2) - 1000) / 1000, 0), 1);
        if rc(4) >= 0.5, a = 0; end
        d = 0;
        if rc(1) > 0, d = min(max((rc(1) - 1500) / 500, -1), 1); end
        s = round(rc(3));  s = min(max(s, -1), 1);
        v_obj = s * a * vmax;
        v_ant = v_obj;                                   % sin rampa
        delta = d * ang_max;
    case 2                                               % AUTO
        fuente = 1;
        if ~completa && n_wp >= 2
            if k < 2, k = 2; end
            while k <= n_wp
                rad = WP(k, 3);  if rad <= 0, rad = radio_def; end
                [llego, v_obj, delta, kappa, psi_ref, xte, dist, sombra] = perseguir( ...
                    lla_a_ne(origen, WP(k - 1, :)), lla_a_ne(origen, WP(k, :)), pos, psi, rad, ...
                    k == n_wp, Ld, L, v_cru, frenado);
                if ~llego, break; end
                k = k + 1;                               % alcanzado: el siguiente tramo
            end
            if k > n_wp
                k = n_wp;  completa = true;
                v_obj = 0;  delta = 0;  kappa = 0;  psi_ref = psi;
            end
        end
        fin = double(completa);
    case 3                                               % RTL
        fuente = 1;
        if ~en_home
            rad = home(3);  if rad <= 0, rad = radio_def; end
            [llego, v_obj, delta, kappa, psi_ref, xte, dist, sombra] = perseguir(rtl', ...
                lla_a_ne(origen, home), pos, psi, rad, true, Ld, L, v_cru, frenado);
            if llego
                en_home = true;  v_obj = 0;  delta = 0;  kappa = 0;  psi_ref = psi;
            end
        end
        fin = double(en_home);
    otherwise                                            % HOLD: parado
        v_ant = 0;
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

g = [k; v; double(completa); delta_est; modo; rtl(1); rtl(2); double(en_home)];
ref = [v; vl / radio_r; vr / radio_r; delta; psi_ref; xte; dist; kappa; k; fin; fuente; ...
       sombra(1); sombra(2)];
end

% -----------------------------------------------------------------------------------------
function [llego, v, delta, kappa, psi_ref, xte, dist, sombra] = perseguir(A, B, P, psi, radio, ultimo, Ld, L, v_cru, frenado)
% Persigue el tramo A → B desde P (todo [x; y] en m respecto de WP0). llego = 1 si ya alcanzó B.
% sombra = el punto que persigue.
d = B - A;  q = P - A;
sombra = P;
largo = norm(d);
dist = norm(d - q);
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

% Punto objetivo: Ld metros por delante de la proyección, sin pasar de B
if largo < 0.01 || dist <= Ld
    obj = d;
else
    obj = t * min(max(s + Ld, 0), largo);
end
sombra = A + obj;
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
