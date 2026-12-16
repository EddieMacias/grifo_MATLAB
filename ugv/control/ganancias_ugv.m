function [Gl, Gr, g] = ganancias_ugv()
%GANANCIAS_UGV  Ganancias de los PID de las ruedas, con los valores por defecto de la CPU0.
%   [Gl, Gr, g] = ganancias_ugv()
%   Gl, Gr  [kp ki kd imax omax] de la rueda izquierda y derecha (para Simulink)
%   g       las mismas con los nombres de los parámetros de GRIFO (PIDLKP, PIDLKI…)
%
%   Valores por defecto de GRIFO_Zynq/sdk/src/cpu0/config_cpu0.c (ICD 7). Unidades:
%   kp en % por m/s, ki en % por m, kd en %·s/m; imax y omax en % de PWM.
%   Para probar otras: cambia Gl o Gr en el workspace y pulsa Run.

g.PIDLKP = 60;  g.PIDLKI = 300;  g.PIDLKD = 0;  g.PIDLIMAX = 50;  g.PIDLOMAX = 100;
g.PIDRKP = 60;  g.PIDRKI = 300;  g.PIDRKD = 0;  g.PIDRIMAX = 50;  g.PIDROMAX = 100;

Gl = [g.PIDLKP g.PIDLKI g.PIDLKD g.PIDLIMAX g.PIDLOMAX];
Gr = [g.PIDRKP g.PIDRKI g.PIDRKD g.PIDRIMAX g.PIDROMAX];
end
