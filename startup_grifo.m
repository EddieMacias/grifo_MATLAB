% STARTUP_GRIFO  Prepara MATLAB para grifo_MATLAB.
%   Ejecútalo una vez al abrir MATLAB en esta carpeta:  >> startup_grifo
%   1) Añade las carpetas del repositorio al path.
%   2) Deja en el workspace los datos de prueba de Simulink, para pulsar Run en ugv_planta.slx:
%        P, p   parámetros del UGV (parametros_ugv.m)
%        u_sim  entradas de la prueba de escalones (12 s a 100 Hz, entradas_escalones.m)
%        x0     estado inicial (parado en el origen, mirando al norte)
%   Para otras entradas, cambia u_sim y x0 después (ver ugv/simulink/LEEME.md).

raiz = fileparts(mfilename('fullpath'));
addpath(fullfile(raiz, 'comun'));
addpath(fullfile(raiz, 'ugv', 'modelos'));
addpath(fullfile(raiz, 'ugv', 'scripts'));
addpath(fullfile(raiz, 'ugv', 'control'));
addpath(fullfile(raiz, 'ugv', 'simulink'));

[P, p] = parametros_ugv();
u_sim  = entradas_escalones();
x0     = zeros(6, 1);

fprintf('grifo_MATLAB listo (%s)\n', raiz);
fprintf('Workspace: P y p (parámetros del UGV), u_sim (escalones, %.0f s a 100 Hz) y x0\n', u_sim.Time(end));
clear raiz
