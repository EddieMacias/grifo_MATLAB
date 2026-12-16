function [modo_sim, rc_sim, t_fin] = escenario_guiado(nombre)
%ESCENARIO_GUIADO  Modo y radio a lo largo del tiempo para ugv_guiado.slx (100 Hz).
%   [modo_sim, rc_sim, t_fin] = escenario_guiado('auto')     AUTO toda la misión (por defecto)
%   [modo_sim, rc_sim, t_fin] = escenario_guiado('rtl')      AUTO 15 s y después RTL a Home
%   [modo_sim, rc_sim, t_fin] = escenario_guiado('manual')   MANUAL con la radio: recto, giros
%                                                            a los dos lados y marcha atrás
%   modo_sim  timeseries: 0 MANUAL · 1 HOLD · 2 AUTO · 3 RTL
%   rc_sim    timeseries: [CH1_us CH3_us sentido radio_perdida]
%             CH1 dirección (1500 centro), CH3 acelerador (1000 = 0 %), sentido +1/0/-1 (CH6)
%   t_fin     duración, s (StopTime)

if nargin < 1 || isempty(nombre), nombre = 'auto'; end
switch lower(nombre)
    case 'auto'
        t_fin = 120;
    case 'rtl'
        t_fin = 60;
    case 'manual'
        t_fin = 24;
    otherwise
        error('Escenario desconocido: %s (auto, rtl o manual)', nombre);
end
t = (0:0.01:t_fin)';
modo = 2 * ones(size(t));
ch1 = 1500 * ones(size(t));  ch3 = 1000 * ones(size(t));
sentido = ones(size(t));  perdida = zeros(size(t));
switch lower(nombre)
    case 'rtl'
        modo(t >= 15) = 3;
    case 'manual'
        modo(:) = 0;
        ch3(t >= 1 & t < 14) = 1500;          % 50 % adelante: 1 m/s con VELMAX = 2
        ch1(t >= 4 & t < 7)  = 1800;          % derecha (60 % de ANGULOMAX)
        ch1(t >= 9 & t < 12) = 1200;          % izquierda
        sentido(t >= 14 & t < 16) = 0;        % neutro: se para
        sentido(t >= 16) = -1;                % marcha atrás
        ch3(t >= 16 & t < 21) = 1300;         % 30 % atrás
        ch1(t >= 18 & t < 21) = 1700;
end
modo_sim = timeseries(modo, t, 'Name', 'modo_sim');
rc_sim = timeseries([ch1 ch3 sentido perdida], t, 'Name', 'rc_sim');
end
