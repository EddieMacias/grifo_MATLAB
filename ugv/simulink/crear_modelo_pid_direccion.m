function crear_modelo_pid_direccion()
%CREAR_MODELO_PID_DIRECCION  Crea ugv_pid_direccion.slx: prueba de dirección en lazo cerrado.
%   >> startup_grifo
%   >> crear_modelo_pid_direccion
%   Después pulsa Run, o ejecuta simular_pid_direccion (también calcula las métricas).
%
%   Referencias (ref_dir: consigna + velocidad de avance)
%        │
%        ▼
%   Controlador (controlador_ugv: PID de ruedas + PID de dirección, discreto a 100 Hz)
%        │ u = [PWM ‰ ×2, servo µs, 0, 0, 0]          ▲
%        ▼                                            │ ZOH 0.01 (encoders, IMU)
%   Planta (modelo_rover) ──▶ Integrador ─────────────┘
%
%   Es lo que hace la pestaña Sintonización con el lazo UGV_STEERING: los PID de las ruedas
%   mantienen la velocidad de avance y el PID de dirección mueve el servo.
%   Usa del workspace: P, p, Gl, Gr, Gd, dir_var, ref_dir y x0 (los crea startup_grifo).

mdl = 'ugv_pid_direccion';
carpeta = fileparts(mfilename('fullpath'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
archivo = fullfile(carpeta, [mdl '.slx']);
if exist(archivo, 'file'), delete(archivo); end
rehash;
new_system(mdl);

% ------------------------------------------------------------------ Bloques
add_block('simulink/Sources/From Workspace', [mdl '/Referencias'], ...
    'VariableName', 'ref_dir', 'SampleTime', '0.01', 'Interpolate', 'off', ...
    'OutputAfterFinalValue', 'Holding final value', 'Position', [30 60 130 90]);
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Controlador'], ...
    'Position', [300 40 440 280]);
fijar_codigo(mdl, 'Controlador', sprintf([ ...
    'function [u, est_n, mon] = controlador(ref, x, est, Gl, Gr, Gd, dir_var, P, cpv, dt)\n' ...
    '%% Control del UGV: ver ugv/control/controlador_ugv.m\n' ...
    '[pwm, servo, est_n, mon] = controlador_ugv(ref, x, est, Gl, Gr, Gd, dir_var, P, cpv, dt);\n' ...
    '%% Como escribir_pwm() de la CPU0: %% -> milesimas. Sin freno y bateria nominal.\n' ...
    'u = [pwm * 10; servo; 0; 0; 0];\n']));
add_block('simulink/Discrete/Unit Delay', [mdl '/Estado_PID'], 'SampleTime', '0.01', ...
    'Position', [330 330 370 360], 'Orientation', 'left');
ic = '[0;0;0;1;0;0;0;1;0;0;0;1]';
try, set_param([mdl '/Estado_PID'], 'InitialCondition', ic);
catch, set_param([mdl '/Estado_PID'], 'X0', ic); end
constante(mdl, 'Gl',      'Gl',            [200 130 240 150]);
constante(mdl, 'Gr',      'Gr',            [200 160 240 180]);
constante(mdl, 'Gd',      'Gd',            [200 190 240 210]);
constante(mdl, 'dir_var', 'dir_var',       [200 220 240 240]);
constante(mdl, 'P_ctrl',  'P',             [200 250 240 270]);
constante(mdl, 'cpv',     'p.encoder_cpv', [200 280 240 300]);
constante(mdl, 'dt',      '0.01',          [200 310 240 330]);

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
add_block('simulink/Sinks/To Workspace', [mdl '/Registro'], 'VariableName', 'dir_sim', ...
    'SaveFormat', 'Timeseries', 'Position', [520 300 620 330]);
add_block('simulink/Signal Routing/Demux', [mdl '/MonDemux'], 'Outputs', '4', ...
    'Position', [520 360 525 440]);
add_block('simulink/Signal Routing/Demux', [mdl '/SalDemux'], 'Outputs', '10', ...
    'Position', [860 200 865 440]);
add_block('simulink/Math Operations/Gain', [mdl '/a_grados'], 'Gain', '180/pi', ...
    'Position', [920 330 960 350]);
add_block('simulink/Sinks/Scope', [mdl '/Direccion_medida'], 'NumInputPorts', '2', 'Position', [1040 40 1080 80]);
add_block('simulink/Sinks/Scope', [mdl '/Angulo_ruedas'],    'NumInputPorts', '2', 'Position', [1040 110 1080 150]);
add_block('simulink/Sinks/Scope', [mdl '/Servo'],            'NumInputPorts', '1', 'Position', [1040 180 1080 210]);
add_block('simulink/Sinks/Scope', [mdl '/Velocidad'],        'NumInputPorts', '1', 'Position', [1040 240 1080 270]);
add_block('simulink/Sinks/XY Graph', [mdl '/Trayectoria'], 'Position', [1040 300 1080 360]);

% ------------------------------------------------------------------ Conexiones
conectar(mdl, 'Referencias/1', 'Controlador/1', 'consigna, v_avance');
conectar(mdl, 'Sensores/1',    'Controlador/2', 'estado medido');
conectar(mdl, 'Estado_PID/1',  'Controlador/3', 'estado PID');
unir(mdl, 'Gl/1', 'Controlador/4');
unir(mdl, 'Gr/1', 'Controlador/5');
unir(mdl, 'Gd/1', 'Controlador/6');
unir(mdl, 'dir_var/1', 'Controlador/7');
unir(mdl, 'P_ctrl/1', 'Controlador/8');
unir(mdl, 'cpv/1', 'Controlador/9');
unir(mdl, 'dt/1', 'Controlador/10');
conectar(mdl, 'Controlador/1', 'Planta/1', 'u');
unir(mdl,     'Controlador/2', 'Estado_PID/1');
conectar(mdl, 'Controlador/3', 'Registro/1', 'mon');
unir(mdl,     'Controlador/3', 'MonDemux/1');
unir(mdl, 'P/1', 'Planta/3');
conectar(mdl, 'Planta/1', 'Integrador/1', 'destado');
conectar(mdl, 'Integrador/1', 'Planta/2', 'estado');
unir(mdl,     'Integrador/1', 'Sensores/1');
conectar(mdl, 'Planta/2', 'Salida/1', 'salida');
unir(mdl,     'Planta/2', 'SalDemux/1');

conectar(mdl, 'MonDemux/1', 'Direccion_medida/1', 'consigna');
conectar(mdl, 'MonDemux/2', 'Direccion_medida/2', 'medida');
conectar(mdl, 'MonDemux/3', 'Angulo_ruedas/1', 'delta pedido (°)');
conectar(mdl, 'MonDemux/4', 'Servo/1', 'servo (us)');
conectar(mdl, 'SalDemux/8', 'a_grados/1', 'delta (rad)');
conectar(mdl, 'a_grados/1', 'Angulo_ruedas/2', 'delta real (°)');
conectar(mdl, 'SalDemux/3', 'Velocidad/1', 'v (m/s)');
conectar(mdl, 'SalDemux/6', 'Trayectoria/1', 'este (m)');
conectar(mdl, 'SalDemux/5', 'Trayectoria/2', 'norte (m)');
for k = [1 2 4 7 9 10], terminar(mdl, sprintf('SalDemux/%d', k), sprintf('T_sal%d', k)); end

for sc = {'Direccion_medida', 'Angulo_ruedas', 'Servo', 'Velocidad'}
    b = [mdl '/' sc{1}];
    set_param(b, 'OpenAtSimulationStart', 'on');
    try, set_param(b, 'ShowLegend', 'on'); catch, end
end
try
    set_param([mdl '/Trayectoria'], 'xmin', '-10', 'xmax', '10', 'ymin', '-10', 'ymax', '10');
catch
end

% ------------------------------------------------------------------ Solver y datos
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', '0.01', ...
          'StopTime', '20', 'ReturnWorkspaceOutputs', 'on');
set_param(mdl, 'InitFcn', sprintf([ ...
    'if ~exist(''P'', ''var'') || ~exist(''p'', ''var''), [P, p] = parametros_ugv(); end\n' ...
    'if ~exist(''Gd'', ''var'') || ~exist(''dir_var'', ''var''), [Gl, Gr, Gd, dir_var] = ganancias_ugv(); end\n' ...
    'if ~exist(''ref_dir'', ''var''), ref_dir = referencias_direccion(dir_var); end\n' ...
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
