function [cfg_n, c] = config_navegacion()
%CONFIG_NAVEGACION  Cómo estima el UGV su posición y su rumbo (navegacion_ugv.m).
%   [cfg_n, c] = config_navegacion()
%   MODO  0 = la verdad de la simulación (sensores perfectos)
%         1 = como la CPU0 hoy: posición = última época del GPS, rumbo = filtro complementario
%             IMU + GPS (fusion_cpu0.c, ICD 10.2), velocidad = encoders
%         2 = EKF (siguiente paso)

c.MODO     = 1;      % cfg_n(1)
c.FUSTAU   = 8;      % s: constante de la corrección del rumbo con el GPS       cfg_n(2)
c.FUSVMIN  = 0.5;    % m/s: velocidad mínima para usar el cog del GPS           cfg_n(3)
c.FUSKBIAS = 0.01;   % ganancia de la corrección del sesgo del giróscopo        cfg_n(4)

cfg_n = [c.MODO c.FUSTAU c.FUSVMIN c.FUSKBIAS];
end
