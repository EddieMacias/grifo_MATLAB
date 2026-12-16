function [cfg, c] = config_guiado()
%CONFIG_GUIADO  Configuración del guiado con los valores por defecto de la CPU0 (config_cpu0.c).
%   [cfg, c] = config_guiado()
%   cfg  vector para guiado_ugv.m:
%        [VELMAX RADIORUEDA BATALLA VIA ACELMAX FRENADOMAX ANGULOMAX LOOKAHEAD VELCRUCERO
%         RADIOWP DIFERENCIAL VELSERVO LOOKAHEADT]
%   c    los mismos con nombre. Para probar otros: cambia cfg en el workspace (por ejemplo
%        cfg(8) = 3 para LOOKAHEAD = 3 m) y vuelve a simular.

c.VELMAX      = 2.0;    % m/s
c.RADIORUEDA  = 0.055;  % m
c.BATALLA     = 0.34;   % m
c.VIA         = 0.233;  % m
c.ACELMAX     = 1.0;    % m/s²
c.FRENADOMAX  = 2.0;    % m/s²
c.ANGULOMAX   = 30;     % °
c.LOOKAHEAD   = 2.0;    % m
c.VELCRUCERO  = 1.0;    % m/s
c.RADIOWP     = 2.0;    % m
c.DIFERENCIAL = 0;      % 0 apagado, 1 encendido (bandera DIFFERENTIAL): cfg(11)
c.VELSERVO    = 180;    % °/s: para estimar el δ que el servo ya alcanzó
c.LOOKAHEADT  = 0;      % s: Δt de la sombra. La sombra va a max(LOOKAHEAD, |v|·Δt) metros por
                        % delante: con 0, distancia fija (como la CPU0); con 2 s, a 1,5 m/s va
                        % a 3 m. cfg(13)

cfg = [c.VELMAX c.RADIORUEDA c.BATALLA c.VIA c.ACELMAX c.FRENADOMAX c.ANGULOMAX ...
       c.LOOKAHEAD c.VELCRUCERO c.RADIOWP c.DIFERENCIAL c.VELSERVO c.LOOKAHEADT];
end
