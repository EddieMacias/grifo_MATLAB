% STARTUP_GRIFO  Prepara MATLAB para grifo_MATLAB.
%   Ejecútalo una vez al abrir MATLAB en esta carpeta:  >> startup_grifo
%   1) Añade las carpetas del repositorio al path.
%   2) Deja en el workspace los datos de prueba de Simulink, para pulsar Run en ugv_planta.slx:
%        P, p   parámetros del UGV (parametros_ugv.m)
%        u_sim  entradas de la prueba de escalones (12 s a 100 Hz, entradas_escalones.m)
%        x0     estado inicial (parado en el origen, mirando al norte)
%      y los de ugv_pid_ruedas.slx:
%        Gl, Gr  ganancias de los PID de las ruedas (ganancias_ugv.m, valores de la CPU0)
%        ref_sim consignas de velocidad de las ruedas (14 s a 100 Hz, referencias_ruedas.m)
%      y los de ugv_pid_direccion.slx:
%        Gd, dir_var  PID de dirección y DIRVARIABLE (0 rumbo, 1 guiñada, 2 ángulo de ruedas)
%        ref_dir      consignas de dirección y velocidad de avance (20 s, referencias_direccion.m)
%      y los de ugv_guiado.slx:
%        WP, n_wp  misión de ejemplo (cuadrado de 10 m, mision_ejemplo.m)
%        cfg       configuración del guiado (config_guiado.m, valores de la CPU0)
%   Para otras entradas, cambia u_sim y x0 después (ver ugv/simulink/LEEME.md).

raiz = fileparts(mfilename('fullpath'));
addpath(fullfile(raiz, 'comun'));
addpath(fullfile(raiz, 'ugv', 'modelos'));
addpath(fullfile(raiz, 'ugv', 'scripts'));
addpath(fullfile(raiz, 'ugv', 'control'));
addpath(fullfile(raiz, 'ugv', 'guiado'));
addpath(fullfile(raiz, 'ugv', 'simulink'));

[P, p] = parametros_ugv();
u_sim  = entradas_escalones();
x0     = zeros(6, 1);
[Gl, Gr, Gd, dir_var] = ganancias_ugv();
ref_sim  = referencias_ruedas(P(11) / 2);
ref_dir  = referencias_direccion(dir_var);
[WP, n_wp] = mision_ejemplo('cuadrado');
cfg      = config_guiado();

fprintf('grifo_MATLAB listo (%s)\n', raiz);
fprintf('Workspace: P y p (parámetros del UGV), u_sim (escalones, %.0f s a 100 Hz) y x0\n', u_sim.Time(end));
fprintf('           Gl y Gr (PID de las ruedas) y ref_sim (consignas, %.0f s)\n', ref_sim.Time(end));
fprintf('           Gd y dir_var (PID de dirección) y ref_dir (consignas, %.0f s)\n', ref_dir.Time(end));
fprintf('           WP y n_wp (misión de %d waypoints) y cfg (guiado)\n', n_wp - 1);
clear raiz
