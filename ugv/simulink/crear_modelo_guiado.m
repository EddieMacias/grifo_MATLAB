function crear_modelo_guiado()
%CREAR_MODELO_GUIADO  Crea ugv_guiado.slx: el UGV recorre una misión en AUTO.
%   >> startup_grifo
%   >> crear_modelo_guiado
%   Después pulsa Run, o ejecuta simular_guiado (dibuja la misión y calcula el error).
%
%   GNC (controlador_auto: guiado + PID de ruedas, discreto a 100 Hz)
%        │ u = [PWM ‰ ×2, servo µs, 0, 0, 0]         ▲
%        ▼                                           │ ZOH 0.01 (encoders, IMU, GPS)
%   Planta (modelo_rover) ──▶ Integrador ────────────┘
%   La simulación se para sola al completar la misión (o a los 120 s).
%   Usa del workspace: P, p, Gl, Gr, WP, n_wp, cfg y x0 (los crea startup_grifo).

mdl = 'ugv_guiado';
carpeta = fileparts(mfilename('fullpath'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
archivo = fullfile(carpeta, [mdl '.slx']);
if exist(archivo, 'file'), delete(archivo); end
rehash;
new_system(mdl);

% ------------------------------------------------------------------ Bloques
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/GNC'], ...
    'Position', [300 40 440 300]);
fijar_codigo(mdl, 'GNC', sprintf([ ...
    'function [u, est_n, mon, fin] = gnc(x, est, WP, n_wp, cfg, Gl, Gr, P, cpv, dt)\n' ...
    '%% Guiado y control en AUTO: ver ugv/guiado/controlador_auto.m\n' ...
    '[pwm, servo, est_n, mon, fin] = controlador_auto(x, est, WP, n_wp, cfg, Gl, Gr, P, cpv, dt);\n' ...
    '%% Como escribir_pwm() de la CPU0: %% -> milesimas. Sin freno y bateria nominal.\n' ...
    'u = [pwm * 10; servo; 0; 0; 0];\n']));
add_block('simulink/Discrete/Unit Delay', [mdl '/Estado_GNC'], 'SampleTime', '0.01', ...
    'Position', [330 340 370 370], 'Orientation', 'left');
ic = '[0;0;0;1;0;0;0;1;2;0;0]';
try, set_param([mdl '/Estado_GNC'], 'InitialCondition', ic);
catch, set_param([mdl '/Estado_GNC'], 'X0', ic); end
constante(mdl, 'WP',     'WP',            [200 100 240 120]);
constante(mdl, 'n_wp',   'n_wp',          [200 130 240 150]);
constante(mdl, 'cfg',    'cfg',           [200 160 240 180]);
constante(mdl, 'Gl',     'Gl',            [200 190 240 210]);
constante(mdl, 'Gr',     'Gr',            [200 220 240 240]);
constante(mdl, 'P_ctrl', 'P',             [200 250 240 270]);
constante(mdl, 'cpv',    'p.encoder_cpv', [200 280 240 300]);
constante(mdl, 'dt',     '0.01',          [200 310 240 330]);
add_block('simulink/Sinks/Stop Simulation', [mdl '/Fin_mision'], 'Position', [520 280 550 300]);

add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Planta'], ...
    'Position', [520 60 640 220]);
fijar_codigo(mdl, 'Planta', sprintf([ ...
    'function [destado, salida] = planta(u, estado, P)\n' ...
    '%% Planta del UGV: ver ugv/modelos/modelo_rover.m\n' ...
    '[destado, salida] = modelo_rover(u, estado, P);\n']));
add_block('simulink/Sources/Constant', [mdl '/P'], 'Value', 'P', 'Position', [450 240 490 260]);
add_block('simulink/Continuous/Integrator', [mdl '/Integrador'], 'Position', [700 80 740 120]);
set_param([mdl '/Integrador'], 'InitialCondition', 'x0');
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Sensores'], 'SampleTime', '0.01', ...
    'Position', [600 420 640 450], 'Orientation', 'left');

add_block('simulink/Sinks/To Workspace', [mdl '/Salida'], 'VariableName', 'salida_sim', ...
    'SaveFormat', 'Timeseries', 'Position', [700 170 800 200]);
add_block('simulink/Sinks/To Workspace', [mdl '/Registro'], 'VariableName', 'gnc_sim', ...
    'SaveFormat', 'Timeseries', 'Position', [520 330 620 360]);
add_block('simulink/Signal Routing/Demux', [mdl '/MonDemux'], 'Outputs', '10', ...
    'Position', [520 380 525 600]);
add_block('simulink/Signal Routing/Demux', [mdl '/SalDemux'], 'Outputs', '10', ...
    'Position', [860 200 865 440]);
add_block('simulink/Sinks/Scope', [mdl '/Velocidad'],          'NumInputPorts', '2', 'Position', [1040 40 1080 80]);
add_block('simulink/Sinks/Scope', [mdl '/Rumbo'],              'NumInputPorts', '2', 'Position', [1040 110 1080 150]);
add_block('simulink/Sinks/Scope', [mdl '/Angulo_ruedas'],      'NumInputPorts', '2', 'Position', [1040 180 1080 220]);
add_block('simulink/Sinks/Scope', [mdl '/Error_transversal'],  'NumInputPorts', '1', 'Position', [1040 250 1080 280]);
add_block('simulink/Sinks/XY Graph', [mdl '/Trayectoria'], 'Position', [1040 300 1080 360]);

% ------------------------------------------------------------------ Conexiones
conectar(mdl, 'Sensores/1',   'GNC/1', 'estado medido');
conectar(mdl, 'Estado_GNC/1', 'GNC/2', 'estado GNC');
unir(mdl, 'WP/1', 'GNC/3');
unir(mdl, 'n_wp/1', 'GNC/4');
unir(mdl, 'cfg/1', 'GNC/5');
unir(mdl, 'Gl/1', 'GNC/6');
unir(mdl, 'Gr/1', 'GNC/7');
unir(mdl, 'P_ctrl/1', 'GNC/8');
unir(mdl, 'cpv/1', 'GNC/9');
unir(mdl, 'dt/1', 'GNC/10');
conectar(mdl, 'GNC/1', 'Planta/1', 'u');
unir(mdl,     'GNC/2', 'Estado_GNC/1');
conectar(mdl, 'GNC/3', 'Registro/1', 'mon');
unir(mdl,     'GNC/3', 'MonDemux/1');
conectar(mdl, 'GNC/4', 'Fin_mision/1', 'fin');
unir(mdl, 'P/1', 'Planta/3');
conectar(mdl, 'Planta/1', 'Integrador/1', 'destado');
conectar(mdl, 'Integrador/1', 'Planta/2', 'estado');
unir(mdl,     'Integrador/1', 'Sensores/1');
conectar(mdl, 'Planta/2', 'Salida/1', 'salida');
unir(mdl,     'Planta/2', 'SalDemux/1');

conectar(mdl, 'MonDemux/1', 'Velocidad/1', 'v_ref (m/s)');
conectar(mdl, 'MonDemux/2', 'Velocidad/2', 'v (m/s)');
conectar(mdl, 'MonDemux/3', 'Rumbo/1', 'psi_ref (°)');
conectar(mdl, 'MonDemux/4', 'Rumbo/2', 'psi (°)');
conectar(mdl, 'MonDemux/5', 'Angulo_ruedas/1', 'delta_ref (°)');
conectar(mdl, 'MonDemux/6', 'Angulo_ruedas/2', 'delta real (°)');
conectar(mdl, 'MonDemux/7', 'Error_transversal/1', 'xte (m, + derecha)');
for k = 8:10, terminar(mdl, sprintf('MonDemux/%d', k), sprintf('T_mon%d', k)); end
conectar(mdl, 'SalDemux/6', 'Trayectoria/1', 'este (m)');
conectar(mdl, 'SalDemux/5', 'Trayectoria/2', 'norte (m)');
for k = [1:4 7:10], terminar(mdl, sprintf('SalDemux/%d', k), sprintf('T_sal%d', k)); end

for sc = {'Velocidad', 'Rumbo', 'Angulo_ruedas', 'Error_transversal'}
    b = [mdl '/' sc{1}];
    set_param(b, 'OpenAtSimulationStart', 'on');
    try, set_param(b, 'ShowLegend', 'on'); catch, end
end
try
    set_param([mdl '/Trayectoria'], 'xmin', '-15', 'xmax', '25', 'ymin', '-15', 'ymax', '25');
catch
end

% ------------------------------------------------------------------ Solver y datos
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', '0.01', ...
          'StopTime', '120', 'ReturnWorkspaceOutputs', 'on');
set_param(mdl, 'InitFcn', sprintf([ ...
    'if ~exist(''P'', ''var'') || ~exist(''p'', ''var''), [P, p] = parametros_ugv(); end\n' ...
    'if ~exist(''Gl'', ''var'') || ~exist(''Gr'', ''var''), [Gl, Gr] = ganancias_ugv(); end\n' ...
    'if ~exist(''WP'', ''var'') || ~exist(''n_wp'', ''var''), [WP, n_wp] = mision_ejemplo(); end\n' ...
    'if ~exist(''cfg'', ''var''), cfg = config_guiado(); end\n' ...
    'if ~exist(''x0'', ''var''), x0 = zeros(6, 1); end\n']));
try, Simulink.BlockDiagram.arrangeSystem(mdl); catch, end

save_system(mdl, archivo);
open_system(mdl);
fprintf('Creado %s\n', archivo);
end

% ---------------------------------------------------------------------------------------
function fijar_codigo(mdl, bloque, codigo)
raiz = sfroot;
b = raiz.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/' bloque]);
b.Script = codigo;
end

function constante(mdl, nombre, valor, pos)
add_block('simulink/Sources/Constant', [mdl '/' nombre], 'Value', valor, 'Position', pos);
end

function terminar(mdl, desde, nombre)
add_block('simulink/Sinks/Terminator', [mdl '/' nombre]);
add_line(mdl, desde, [nombre '/1'], 'autorouting', 'on');
end

function conectar(mdl, desde, hasta, nombre)
h = add_line(mdl, desde, hasta, 'autorouting', 'on');
if ~isempty(nombre), set_param(h, 'Name', nombre); end
end

function unir(mdl, desde, hasta)
add_line(mdl, desde, hasta, 'autorouting', 'on');
end
