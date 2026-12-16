function [Gl, Gr, Gd, dir_var, g] = ganancias_ugv()
%GANANCIAS_UGV  Ganancias de los PID del UGV, con los valores por defecto de la CPU0.
%   [Gl, Gr, Gd, dir_var, g] = ganancias_ugv()
%   Gl, Gr   [kp ki kd imax omax] de la rueda izquierda y derecha (PIDL*, PIDR*)
%   Gd       [kp ki kd imax omax] del PID de dirección (DIR*)
%   dir_var  DIRVARIABLE: 0 rumbo (°), 1 velocidad de guiñada (°/s), 2 ángulo de ruedas (°)
%   g        las mismas con los nombres de los parámetros de GRIFO (PIDLKP, DIRKP…)
%
%   Valores por defecto de GRIFO_Zynq/sdk/src/cpu0/config_cpu0.c (ICD 7). Unidades:
%   · ruedas: kp en % por m/s, ki en % por m, kd en %·s/m; imax y omax en % de PWM;
%   · dirección: salida en ° de rueda; kp en ° de rueda por unidad de error (° o °/s);
%     imax y omax en ° de rueda (omax queda además limitado al ángulo máximo).
%   Para probar otras: cambia Gl, Gr, Gd o dir_var en el workspace y vuelve a simular.

g.PIDLKP = 60;  g.PIDLKI = 300;  g.PIDLKD = 0;  g.PIDLIMAX = 100; g.PIDLOMAX = 100;
g.PIDRKP = 60;  g.PIDRKI = 300;  g.PIDRKD = 0;  g.PIDRIMAX = 100; g.PIDROMAX = 100;
g.DIRKP  = 1.5; g.DIRKI  = 0.5;  g.DIRKD  = 0.1; g.DIRIMAX = 3;   g.DIROMAX  = 30;
g.DIRVARIABLE = 0;

Gl = [g.PIDLKP g.PIDLKI g.PIDLKD g.PIDLIMAX g.PIDLOMAX];
Gr = [g.PIDRKP g.PIDRKI g.PIDRKD g.PIDRIMAX g.PIDROMAX];
Gd = [g.DIRKP  g.DIRKI  g.DIRKD  g.DIRIMAX  g.DIROMAX];
dir_var = g.DIRVARIABLE;
end
