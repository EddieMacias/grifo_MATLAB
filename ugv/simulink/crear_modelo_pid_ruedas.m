function crear_modelo_pid_ruedas()
%CREAR_MODELO_PID_RUEDAS  Crea ugv_pid_ruedas.slx: los PID de las ruedas en lazo cerrado con la planta.
%   >> startup_grifo
%   >> crear_modelo_pid_ruedas
%   Después pulsa Run en el modelo, o ejecuta simular_pid_ruedas (también calcula las métricas).
%
%   Referencias (ref_sim) ──▶ Controlador (controlador_ruedas → pid_rueda, discreto a 100 Hz)
%        ▲                         │ PWM en %  ×10 → ‰
%        │                         ▼
%   ZOH 0.01 ◀── v/radio ◀── Integrador ◀── Planta (modelo_rover)
%
%   · La medida sale del estado del Integrador (velocidad de cada rueda), como un encoder:
%     así no hay lazo algebraico. Si p.encoder_cpv > 0 se cuantiza como a 100 Hz.
%   · El estado de los dos PID (8×1) vuelve por un Unit Delay: es lo que en la CPU0 serán las
%     variables estáticas del controlador.
%   Usa del workspace: P, p, Gl, Gr, ref_sim y x0 (los crea startup_grifo; si faltan, el InitFcn).

mdl = 'ugv_pid_ruedas';
carpeta = fileparts(mfilename('fullpath'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
archivo = fullfile(carpeta, [mdl '.slx']);
if exist(archivo, 'file'), delete(archivo); end
rehash;
new_system(mdl);

% ------------------------------------------------------------------ Referencias
add_block('simulink/Sources/From Workspace', [mdl '/Referencias'], ...
    'VariableName', 'ref_sim', 'SampleTime', '0.01', 'Interpolate', 'off', ...
    'OutputAfterFinalValue', 'Holding final value', 'Position', [30 60 130 90]);
add_block('simulink/Signal Routing/Demux', [mdl '/RefDemux'], 'Outputs', '5', ...
    'Position', [170 30 175 170]);
add_block('simulink/Signal Routing/Mux', [mdl '/RefMux'], 'Inputs', '2', ...
    'Position', [230 40 235 90]);

% ------------------------------------------------------------------ Controlador (discreto)
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Controlador'], ...
    'Position', [330 40 470 260]);
fijar_codigo(mdl, 'Controlador', sprintf([ ...
    'function [pwm, est_n, med] = controlador(w_ref, w, est, Gl, Gr, radio, cpv, dt)\n' ...
    '%% PID de velocidad de las ruedas: ver ugv/control/controlador_ruedas.m\n' ...
    '[pwm, est_n, med] = controlador_ruedas(w_ref, w, est, Gl, Gr, radio, cpv, dt);\n']));
add_block('simulink/Discrete/Unit Delay', [mdl '/Estado_PID'], 'SampleTime', '0.01', ...
    'Position', [360 300 400 330], 'Orientation', 'left');
try
    set_param([mdl '/Estado_PID'], 'InitialCondition', '[0;0;0;1;0;0;0;1]');
catch
    set_param([mdl '/Estado_PID'], 'X0', '[0;0;0;1;0;0;0;1]');            % versiones antiguas
end
constante(mdl, 'Gl',    'Gl',            [230 120 270 140]);
constante(mdl, 'Gr',    'Gr',            [230 150 270 170]);
constante(mdl, 'radio', 'P(11)/2',       [230 180 270 200]);
constante(mdl, 'cpv',   'p.encoder_cpv', [230 210 270 230]);
constante(mdl, 'dt',    '0.01',          [230 240 270 260]);

add_block('simulink/Signal Routing/Demux', [mdl '/PwmDemux'], 'Outputs', '2', ...
    'Position', [520 40 525 90]);
add_block('simulink/Signal Routing/Demux', [mdl '/MedDemux'], 'Outputs', '2', ...
    'Position', [520 200 525 250]);
add_block('simulink/Math Operations/Gain', [mdl '/a_milesimas_l'], 'Gain', '10', ...
    'Position', [570 35 610 55]);
add_block('simulink/Math Operations/Gain', [mdl '/a_milesimas_r'], 'Gain', '10', ...
    'Position', [570 75 610 95]);

% ------------------------------------------------------------------ Planta (continua)
add_block('simulink/Signal Routing/Mux', [mdl '/U'], 'Inputs', '6', ...
    'Position', [660 30 665 200]);
constante(mdl, 'V_bat', '0', [600 170 630 190]);
add_block('simulink/Sources/Constant', [mdl '/P'], 'Value', 'P', 'Position', [690 240 730 260]);
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Planta'], ...
    'Position', [760 60 880 240]);
fijar_codigo(mdl, 'Planta', sprintf([ ...
    'function [destado, salida] = planta(u, estado, P)\n' ...
    '%% Planta del UGV: ver ugv/modelos/modelo_rover.m\n' ...
    '[destado, salida] = modelo_rover(u, estado, P);\n']));
add_block('simulink/Continuous/Integrator', [mdl '/Integrador'], 'Position', [930 80 970 120]);
set_param([mdl '/Integrador'], 'InitialCondition', 'x0');
add_block('simulink/Signal Routing/Demux', [mdl '/Estados'], 'Outputs', '6', ...
    'Position', [1010 280 1015 400]);
add_block('simulink/Signal Routing/Mux', [mdl '/V_ruedas'], 'Inputs', '2', ...
    'Position', [1060 280 1065 320]);
add_block('simulink/Math Operations/Gain', [mdl '/a_rad_s'], 'Gain', '2/P(11)', ...
    'Position', [990 450 1030 480], 'Orientation', 'left');
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Encoder'], 'SampleTime', '0.01', ...
    'Position', [900 450 940 480], 'Orientation', 'left');

% ------------------------------------------------------------------ Registro y scopes
add_block('simulink/Sinks/To Workspace', [mdl '/Salida'], 'VariableName', 'salida_sim', ...
    'SaveFormat', 'Timeseries', 'Position', [930 170 1030 200]);
add_block('simulink/Signal Routing/Mux', [mdl '/RegMux'], 'Inputs', '3', ...
    'Position', [560 300 565 380]);
add_block('simulink/Sinks/To Workspace', [mdl '/Registro'], 'VariableName', 'ctrl_sim', ...
    'SaveFormat', 'Timeseries', 'Position', [600 325 700 355]);
add_block('simulink/Signal Routing/Demux', [mdl '/SalDemux'], 'Outputs', '10', ...
    'Position', [930 500 935 700]);
add_block('simulink/Sinks/Scope', [mdl '/Rueda_izq'], 'NumInputPorts', '2', 'Position', [700 420 740 460]);
add_block('simulink/Sinks/Scope', [mdl '/Rueda_der'], 'NumInputPorts', '2', 'Position', [700 480 740 520]);
add_block('simulink/Sinks/Scope', [mdl '/PWM'],       'NumInputPorts', '2', 'Position', [700 540 740 580]);
add_block('simulink/Sinks/Scope', [mdl '/Velocidad'], 'NumInputPorts', '1', 'Position', [1010 590 1050 620]);

% ------------------------------------------------------------------ Conexiones
conectar(mdl, 'Referencias/1', 'RefDemux/1', '');
conectar(mdl, 'RefDemux/1', 'RefMux/1', 'wl_ref (rad/s)');
unir(mdl,     'RefDemux/1', 'Rueda_izq/1');
conectar(mdl, 'RefDemux/2', 'RefMux/2', 'wr_ref (rad/s)');
unir(mdl,     'RefDemux/2', 'Rueda_der/1');
conectar(mdl, 'RefDemux/3', 'U/3', 'servo (us)');
conectar(mdl, 'RefDemux/4', 'U/4', 'freno_izq (m/s2)');
conectar(mdl, 'RefDemux/5', 'U/5', 'freno_der (m/s2)');
conectar(mdl, 'RefMux/1',   'Controlador/1', 'w_ref');
unir(mdl,     'RefMux/1',   'RegMux/1');
conectar(mdl, 'Encoder/1',  'Controlador/2', 'w encoder (rad/s)');
conectar(mdl, 'Estado_PID/1', 'Controlador/3', 'estado PID');
unir(mdl, 'Gl/1',    'Controlador/4');
unir(mdl, 'Gr/1',    'Controlador/5');
unir(mdl, 'radio/1', 'Controlador/6');
unir(mdl, 'cpv/1',   'Controlador/7');
unir(mdl, 'dt/1',    'Controlador/8');
conectar(mdl, 'Controlador/1', 'PwmDemux/1', 'PWM (%)');
unir(mdl,     'Controlador/1', 'RegMux/3');
unir(mdl,     'Controlador/2', 'Estado_PID/1');
conectar(mdl, 'Controlador/3', 'MedDemux/1', 'w medida (rad/s)');
unir(mdl,     'Controlador/3', 'RegMux/2');
conectar(mdl, 'PwmDemux/1', 'a_milesimas_l/1', 'u_l (%)');
unir(mdl,     'PwmDemux/1', 'PWM/1');
conectar(mdl, 'PwmDemux/2', 'a_milesimas_r/1', 'u_r (%)');
unir(mdl,     'PwmDemux/2', 'PWM/2');
conectar(mdl, 'MedDemux/1', 'Rueda_izq/2', 'wl (rad/s)');
conectar(mdl, 'MedDemux/2', 'Rueda_der/2', 'wr (rad/s)');
conectar(mdl, 'a_milesimas_l/1', 'U/1', 'PWM_izq (‰)');
conectar(mdl, 'a_milesimas_r/1', 'U/2', 'PWM_der (‰)');
unir(mdl, 'V_bat/1', 'U/6');
conectar(mdl, 'U/1', 'Planta/1', 'u');
unir(mdl, 'P/1', 'Planta/3');
conectar(mdl, 'Planta/1', 'Integrador/1', 'destado');
conectar(mdl, 'Integrador/1', 'Planta/2', 'estado');
unir(mdl,     'Integrador/1', 'Estados/1');
conectar(mdl, 'Estados/1', 'V_ruedas/1', 'v_izq (m/s)');
conectar(mdl, 'Estados/2', 'V_ruedas/2', 'v_der (m/s)');
for k = 3:6, terminar(mdl, sprintf('Estados/%d', k), sprintf('T_est%d', k)); end
unir(mdl, 'V_ruedas/1', 'a_rad_s/1');
unir(mdl, 'a_rad_s/1', 'Encoder/1');
conectar(mdl, 'Planta/2', 'Salida/1', 'salida');
unir(mdl,     'Planta/2', 'SalDemux/1');
conectar(mdl, 'SalDemux/3', 'Velocidad/1', 'v (m/s)');
for k = [1 2 4:10], terminar(mdl, sprintf('SalDemux/%d', k), sprintf('T_sal%d', k)); end
unir(mdl, 'RegMux/1', 'Registro/1');

for sc = {'Rueda_izq', 'Rueda_der', 'PWM', 'Velocidad'}
    b = [mdl '/' sc{1}];
    set_param(b, 'OpenAtSimulationStart', 'on');
    try, set_param(b, 'ShowLegend', 'on'); catch, end
end

% ------------------------------------------------------------------ Solver y datos
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', '0.01', ...
          'StopTime', '14', 'ReturnWorkspaceOutputs', 'on');
set_param(mdl, 'InitFcn', sprintf([ ...
    'if ~exist(''P'', ''var'') || ~exist(''p'', ''var''), [P, p] = parametros_ugv(); end\n' ...
    'if ~exist(''Gl'', ''var'') || ~exist(''Gr'', ''var''), [Gl, Gr] = ganancias_ugv(); end\n' ...
    'if ~exist(''ref_sim'', ''var''), ref_sim = referencias_ruedas(P(11)/2); end\n' ...
    'if ~exist(''x0'', ''var''), x0 = zeros(6, 1); end\n']));
try, Simulink.BlockDiagram.arrangeSystem(mdl); catch, end     % ordena el dibujo (R2018b o posterior)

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
% Une dos puertos y nombra la señal (sale en la leyenda de los scopes)
h = add_line(mdl, desde, hasta, 'autorouting', 'on');
if ~isempty(nombre), set_param(h, 'Name', nombre); end
end

function unir(mdl, desde, hasta)
add_line(mdl, desde, hasta, 'autorouting', 'on');
end
