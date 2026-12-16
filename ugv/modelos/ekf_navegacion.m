function [nav, s] = ekf_navegacion(med, P, cfg_n, origen, s, dt)
%EKF_NAVEGACION  Filtro de Kalman extendido de la navegación del UGV (modo 2 de navegacion_ugv).
%#codegen
%   Estado X = [x; y; ψ; v; b]: posición (m, x = norte, y = este, desde WP0), rumbo (rad,
%   0 = norte, horario), velocidad de avance (m/s, < 0 marcha atrás) y sesgo del giróscopo (rad/s).
%
%   Predicción, cada 10 ms, con el giróscopo (gz):
%       x += v·cos ψ·dt     y += v·sin ψ·dt     ψ += (gz − b)·dt     v, b: paseo aleatorio
%   Correcciones:
%     · encoders, cada 10 ms:  z = (wl + wr)/2 · radio  →  v
%     · parado más de 1 s:      z = 0  →  v,   z = gz  →  b      (el giro real es 0)
%     · GPS, en cada época:     z = posición  →  x, y  compensando el retardo:
%                                h = [x − v·cos ψ·d; y − v·sin ψ·d]
%                               z = velocidad  →  |v|
%                               z = cog  →  ψ − (gz − b)·d   (solo avanzando a más de FUSVMIN
%                                                            y sin girar fuerte)
%     Las medidas del GPS muy lejos de lo esperado (más de 3-4σ) se descartan.
%   Arranque: en la primera época del GPS, x, y = GPS; ψ = 0 con mucha incertidumbre (30°): la
%   corrige el cog al empezar a avanzar (por encima de 1,6·FUSVMIN, para que el primero sea
%   bueno). rumbo_valido = 1 cuando σψ < 5°.
%   Salida nav = [wl; wr; lat; lon; psi; v; rumbo_valido; sesgo]  (psi en °, sesgo en °/s)

d2r = pi / 180;
radio = P(11) / 2;
qa = cfg_n(5);  qb = cfg_n(6) * d2r;  qg = cfg_n(7) * d2r;
rg = cfg_n(8);  rv = cfg_n(9);  re = cfg_n(10);  ret = cfg_n(11);  vmin = cfg_n(3);

ini = s(11) >= 0.5;  parado = s(12);
X = s(13:17);
C = reshape(s(18:42), 5, 5);
gz = med(8) * d2r;
v_enc = (med(1) + med(2)) / 2 * radio;

if ~ini
    if med(7) >= 0.5                              % primera época del GPS
        p = lla_a_ne(origen, [med(3) med(4)]);
        X = [p(1); p(2); 0; v_enc; 0];
        C = diag([rg^2, rg^2, (30 * d2r)^2, 0.1^2, (1 * d2r)^2]);
        ini = true;
    end
else
    % ---------------------------------------------------------------- predicción
    c = cos(X(3));  sn = sin(X(3));  v = X(4);
    X = X + [v * c * dt; v * sn * dt; (gz - X(5)) * dt; 0; 0];
    F = eye(5);
    F(1, 3) = -v * sn * dt;  F(1, 4) = c * dt;
    F(2, 3) =  v * c * dt;   F(2, 4) = sn * dt;
    F(3, 5) = -dt;
    Q = diag([1e-4, 1e-4, (qg * dt)^2, (qa * dt)^2, qb^2 * dt]);
    C = F * C * F' + Q;

    % ---------------------------------------------------------------- encoders
    [X, C] = corregir(X, C, v_enc - X(4), [0 0 0 1 0], re^2);
    if abs(v_enc) < 0.01 && abs(med(8)) < 5
        parado = parado + 1;
    else
        parado = 0;
    end
    if parado > 100                               % parado: v = 0 y el giróscopo mide su sesgo
        [X, C] = corregir(X, C, 0 - X(4), [0 0 0 1 0], 0.01^2);
        [X, C] = corregir(X, C, gz - X(5), [0 0 0 0 1], qg^2);
    end

    % ---------------------------------------------------------------- GPS
    if med(7) >= 0.5
        p = lla_a_ne(origen, [med(3) med(4)]);
        c = cos(X(3));  sn = sin(X(3));  v = X(4);
        h = [X(1) - v * c * ret; X(2) - v * sn * ret];
        H = [1 0  v * sn * ret -c * ret 0;
             0 1 -v * c * ret  -sn * ret 0];
        inn = p - h;
        if inn' * ((H * C * H' + rg^2 * eye(2)) \ inn) <= 16   % descarta un salto atípico (χ², 2 ejes)
            [X, C] = corregir(X, C, inn, H, rg^2 * eye(2));
        end
        % velocidad sobre el suelo
        sg = 1;  if X(4) < 0, sg = -1; end
        [X, C] = corregir(X, C, med(5) - abs(X(4)), [0 0 0 sg 0], rv^2);
        % rumbo de avance (cog), solo avanzando y sin girar fuerte
        r = gz - X(5);
        % Con el rumbo aún sin fijar (σψ > 10°), espera a ir a 1,6·FUSVMIN: el cog es mejor
        vc = vmin;  if C(3, 3) > (10 * d2r)^2, vc = 1.6 * vmin; end
        if med(6) >= 0 && med(5) > vc && X(4) > 0.1 && abs(r) < 30 * d2r
            hc = X(3) - r * ret;
            e = mod(med(6) * d2r - hc + pi, 2 * pi) - pi;
            Rc = max((rv / med(5))^2, (1 * d2r)^2);
            Hc = [0 0 1 0 ret];
            if e^2 <= 9 * (Hc * C * Hc' + Rc)          % descarta un cog atípico (> 3σ)
                [X, C] = corregir(X, C, e, Hc, Rc);
            end
        end
    end
end
X(3) = mod(X(3), 2 * pi);
C = (C + C') / 2;

lla = ne_a_lla(origen, X(1), X(2));
valido = double(ini && sqrt(C(3, 3)) < 5 * d2r);
nav = [med(1); med(2); lla(1); lla(2); X(3) / d2r; X(4); valido; X(5) / d2r];
s(11) = double(ini);  s(12) = parado;  s(13:17) = X;  s(18:42) = C(:);
end

function [X, C] = corregir(X, C, innov, H, R)
% Corrección de Kalman con la innovación ya calculada (z − h(X)).
S = H * C * H' + R;
K = C * H' / S;
X = X + K * innov;
C = (eye(5) - K * H) * C;
end
