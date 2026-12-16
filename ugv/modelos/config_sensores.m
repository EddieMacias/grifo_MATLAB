function [cfg_s, c] = config_sensores()
%CONFIG_SENSORES  Errores de los sensores simulados (sensores_ugv.m).
%   [cfg_s, c] = config_sensores()
%   cfg_s  vector para sensores_ugv.m; c los mismos con nombre. Para probar otros, cambia cfg_s
%          en el workspace (por ejemplo cfg_s(5) = 2 para un GPS peor) y vuelve a simular.
%   Valores orientativos del u-blox M9N (sin RTK) y de la IMU CMP10A: ajústalos con logs reales.

c.IDEAL         = 0;       % 1 = sensores perfectos a 100 Hz (sin ruido ni retardo)     cfg_s(1)
c.ENCODER_CPV   = 679.2;   % cuentas del encoder por vuelta de rueda                    cfg_s(2)
c.GPS_HZ        = 5;       % épocas por segundo                                         cfg_s(3)
c.GPS_RETARDO   = 0.15;    % s: la época llega con este retraso (máx. 0,49 s)           cfg_s(4)
c.GPS_SIGMA     = 0.8;     % m: error lento de la posición (deriva, por eje)            cfg_s(5)
c.GPS_TAU       = 20;      % s: tiempo de correlación de ese error                      cfg_s(6)
c.GPS_RUIDO     = 0.3;     % m: ruido rápido de la posición en cada época, por eje      cfg_s(7)
c.GPS_SIGMA_VEL = 0.05;    % m/s: ruido de la velocidad, por eje (de él sale el cog)    cfg_s(8)
c.GPS_VEL_COG   = 0.3;     % m/s: por debajo, el GPS no da rumbo de avance (cog = -1)   cfg_s(9)
c.GYRO_SESGO    = 0.5;     % °/s: sesgo del giróscopo z                                 cfg_s(10)
c.GYRO_RUIDO    = 0.3;     % °/s: ruido del giróscopo en cada muestra (100 Hz)          cfg_s(11)
c.SEMILLA       = 12345;   % del ruido: la misma semilla repite la misma simulación     cfg_s(12)
c.GPS_CORTE_INI = 0;       % s: corte de GPS (sin épocas) desde aquí...                 cfg_s(13)
c.GPS_CORTE_FIN = 0;       % s: ...hasta aquí. Iguales = sin corte                      cfg_s(14)

cfg_s = [c.IDEAL c.ENCODER_CPV c.GPS_HZ c.GPS_RETARDO c.GPS_SIGMA c.GPS_TAU c.GPS_RUIDO ...
         c.GPS_SIGMA_VEL c.GPS_VEL_COG c.GYRO_SESGO c.GYRO_RUIDO c.SEMILLA ...
         c.GPS_CORTE_INI c.GPS_CORTE_FIN];
end
