function crear_modelo_ugv()
%CREAR_MODELO_UGV  Crea ugv_planta.slx: la planta del rover en Simulink, a 100 Hz.
%   >> startup_grifo
%   >> crear_modelo_ugv
%
%   Bloques:  Entradas (From Workspace, u_sim) → Planta (MATLAB Function → modelo_rover)
%             → Integrador (6 estados, condición inicial x0) → realimentado a Planta
%             Planta.salida → Salida (To Workspace, salida_sim)
%   Solver:   paso fijo, ode4 (Runge-Kutta), 0.01 s = 100 Hz, como el bucle de la CPU0.
%   Usa del workspace base: u_sim (timeseries de 6 columnas), P y x0. Los crean
%   simular_escalones.m y simular_desde_log.m; si pulsas Run sin ellos, el InitFcn del
%   modelo crea los de la prueba de escalones.

mdl = 'ugv_planta';
carpeta = fileparts(mfilename('fullpath'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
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
