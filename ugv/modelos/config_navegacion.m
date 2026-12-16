function [cfg_n, c] = config_navegacion()
%CONFIG_NAVEGACION  Cómo estima el UGV su posición y su rumbo (navegacion_ugv.m).
%   [cfg_n, c] = config_navegacion()
%   MODO  0 = la verdad de la simulación (sensores perfectos)
%         1 = como la CPU0 hoy: posición = última época del GPS, rumbo = filtro complementario
%             IMU + GPS (fusion_cpu0.c, ICD 10.2), velocidad = encoders
%         2 = EKF de 5 estados [x y ψ v sesgo]: predice a 100 Hz con el giróscopo y corrige con
%             los encoders (100 Hz) y el GPS (posición, velocidad y cog, a 5 Hz)
%   Los EKF_* son las incertidumbres que supone el filtro (1σ): sintonízalos con logs reales.

c.MODO          = 2;      % cfg_n(1)
c.FUSTAU        = 8;      % s: complementario, constante de la corrección del rumbo  cfg_n(2)
c.FUSVMIN       = 0.5;    % m/s: velocidad mínima para usar el cog del GPS (1 y 2)   cfg_n(3)
c.FUSKBIAS      = 0.01;   % complementario, ganancia del sesgo                       cfg_n(4)
c.EKF_Q_ACEL    = 0.5;    % m/s²: cuánto puede cambiar la velocidad (proceso)        cfg_n(5)
c.EKF_Q_SESGO   = 0.005;  % °/s/√s: deriva del sesgo del giróscopo (proceso)         cfg_n(6)
c.EKF_Q_GYRO    = 0.3;    % °/s: ruido del giróscopo (proceso)                       cfg_n(7)
c.EKF_R_GPS     = 1.0;    % m: error de la posición del GPS (medida)                 cfg_n(8)
c.EKF_R_VEL     = 0.1;    % m/s: error de la velocidad del GPS (medida)              cfg_n(9)
c.EKF_R_ENC     = 0.05;   % m/s: error de la velocidad de los encoders (medida)      cfg_n(10)
c.EKF_RETARDO   = 0.15;   % s: retardo del GPS que compensa el filtro                cfg_n(11)

cfg_n = [c.MODO c.FUSTAU c.FUSVMIN c.FUSKBIAS c.EKF_Q_ACEL c.EKF_Q_SESGO c.EKF_Q_GYRO ...
         c.EKF_R_GPS c.EKF_R_VEL c.EKF_R_ENC c.EKF_RETARDO];
end
