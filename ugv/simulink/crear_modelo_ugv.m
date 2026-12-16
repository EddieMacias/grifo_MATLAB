function crear_modelo_ugv()
%CREAR_MODELO_UGV  Crea ugv_planta.slx: la planta del rover en Simulink, a 100 Hz.
%   >> startup_grifo
%   >> crear_modelo_ugv
%
%   Bloques:  Entradas (From Workspace, u_sim) → Planta (MATLAB Function → modelo_rover)
%             → Integrador (6 estados, condición inicial x0) → realimentado a Planta
%             Planta.salida → Salida (To Workspace, salida_sim) y a los scopes:
%             Velocidad, Ruedas, Direccion_y_rumbo (en grados) y Trayectoria (XY: este, norte)
%   Solver:   paso fijo, ode4 (Runge-Kutta), 0.01 s = 100 Hz, como el bucle de la CPU0.
%   Usa del workspace base: u_sim (timeseries de 6 columnas), P y x0. Los crean
%   simular_escalones.m y simular_desde_log.m; si pulsas Run sin ellos, el InitFcn del
%   modelo crea los de la prueba de escalones.

mdl = 'ugv_planta';
carpeta = fileparts(mfilename('fullpath'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
% El .slx se genera con este script: se borra el anterior para que no haya dos con el mismo nombre
archivo = fullfile(carpeta, [mdl '.slx']);
if exist(archivo, 'file'), delete(archivo); end
rehash;
new_system(mdl);

% --- Bloques ---
add_block('simulink/Sources/From Workspace', [mdl '/Entradas'], ...
    'VariableName', 'u_sim', 'SampleTime', '0.01', 'Interpolate', 'off', ...
    'OutputAfterFinalValue', 'Holding final value', 'Position', [40 90 140 120]);
add_block('simulink/Sources/Constant', [mdl '/P'], 'Value', 'P', ...
    'Position', [60 200 120 230]);
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Planta'], ...
    'Position', [230 80 360 240]);
add_block('simulink/Continuous/Integrator', [mdl '/Integrador'], ...
    'InitialCondition', 'x0', 'Position', [440 95 480 135]);
add_block('simulink/Sinks/To Workspace', [mdl '/Salida'], ...
    'VariableName', 'salida_sim', 'SaveFormat', 'Timeseries', 'Position', [440 190 540 220]);

% Código del bloque MATLAB Function (sus puertos salen de la firma)
raiz = sfroot;
bloque = raiz.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Planta']);
bloque.Script = sprintf(['function [destado, salida] = planta(u, estado, P)\n' ...
                         '%% Planta del UGV: ver ugv/modelos/modelo_rover.m\n' ...
                         '[destado, salida] = modelo_rover(u, estado, P);\n']);

% --- Conexiones ---
add_line(mdl, 'Entradas/1',   'Planta/1', 'autorouting', 'on');
add_line(mdl, 'Integrador/1', 'Planta/2', 'autorouting', 'on');
add_line(mdl, 'P/1',          'Planta/3', 'autorouting', 'on');
add_line(mdl, 'Planta/1',     'Integrador/1', 'autorouting', 'on');
add_line(mdl, 'Planta/2',     'Salida/1', 'autorouting', 'on');

% --- Visualización: scopes y trayectoria, sin exportar nada ---
% salida = [v_izq v_der v omega x y psi delta w_izq w_der]
add_block('simulink/Signal Routing/Demux', [mdl '/Demux'], 'Outputs', '10', ...
    'Position', [600 40 605 420]);
add_line(mdl, 'Planta/2', 'Demux/1', 'autorouting', 'on');

add_block('simulink/Sinks/Scope', [mdl '/Velocidad'], 'NumInputPorts', '3', ...
    'Position', [760 30 800 90]);
add_block('simulink/Sinks/Scope', [mdl '/Ruedas'], 'NumInputPorts', '2', ...
    'Position', [760 120 800 170]);
add_block('simulink/Math Operations/Gain', [mdl '/a_grados_delta'], 'Gain', '180/pi', ...
    'Position', [680 200 720 230]);
add_block('simulink/Math Operations/Gain', [mdl '/a_grados_psi'], 'Gain', '180/pi', ...
    'Position', [680 250 720 280]);
add_block('simulink/Sinks/Scope', [mdl '/Direccion_y_rumbo'], 'NumInputPorts', '2', ...
    'Position', [760 205 800 275]);
add_block('simulink/Sinks/XY Graph', [mdl '/Trayectoria'], 'Position', [760 320 800 380]);
add_block('simulink/Sinks/Terminator', [mdl '/omega'], 'Position', [680 300 700 320]);

conectar(mdl, 'Demux/1',  'Velocidad/1', 'v_izq (m/s)');
conectar(mdl, 'Demux/2',  'Velocidad/2', 'v_der (m/s)');
conectar(mdl, 'Demux/3',  'Velocidad/3', 'v (m/s)');
conectar(mdl, 'Demux/4',  'omega/1', 'omega (rad/s)');
conectar(mdl, 'Demux/5',  'Trayectoria/2', 'norte (m)');      % XY Graph: entrada 1 = X, 2 = Y
conectar(mdl, 'Demux/6',  'Trayectoria/1', 'este (m)');
conectar(mdl, 'Demux/7',  'a_grados_psi/1', 'psi (rad)');
conectar(mdl, 'Demux/8',  'a_grados_delta/1', 'delta (rad)');
conectar(mdl, 'Demux/9',  'Ruedas/1', 'w_izq (rad/s)');
conectar(mdl, 'Demux/10', 'Ruedas/2', 'w_der (rad/s)');
conectar(mdl, 'a_grados_delta/1', 'Direccion_y_rumbo/1', 'delta (°, + derecha)');
conectar(mdl, 'a_grados_psi/1',   'Direccion_y_rumbo/2', 'psi (°, horario desde el norte)');

for sc = {'Velocidad', 'Ruedas', 'Direccion_y_rumbo'}
    b = [mdl '/' sc{1}];
    set_param(b, 'OpenAtSimulationStart', 'on');
    try, set_param(b, 'ShowLegend', 'on'); catch, end            % según la versión de MATLAB
end
try                                                              % XY Graph antiguo: ejes fijos
    set_param([mdl '/Trayectoria'], 'xmin', '-10', 'xmax', '10', 'ymin', '-10', 'ymax', '10');
catch
end

% --- Solver: paso fijo a 100 Hz ---
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', '0.01', ...
          'StopTime', '12', 'ReturnWorkspaceOutputs', 'on');

% --- Al pulsar Run: si faltan P, u_sim o x0 en el workspace, crea los de la prueba de escalones ---
set_param(mdl, 'InitFcn', sprintf(['if ~exist(''P'', ''var''), P = parametros_ugv(); end\n' ...
    'if ~exist(''u_sim'', ''var''), u_sim = entradas_escalones(); end\n' ...
    'if ~exist(''x0'', ''var''), x0 = zeros(6, 1); end\n']));

save_system(mdl, fullfile(carpeta, [mdl '.slx']));
open_system(mdl);
fprintf('Creado %s\n', fullfile(carpeta, [mdl '.slx']));
end

function conectar(mdl, desde, hasta, nombre)
% Une dos puertos y pone nombre a la señal (sale en la leyenda de los scopes)
h = add_line(mdl, desde, hasta, 'autorouting', 'on');
set_param(h, 'Name', nombre);
end
