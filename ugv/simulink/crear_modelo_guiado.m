function crear_modelo_guiado()
%CREAR_MODELO_GUIADO  Crea ugv_guiado.slx: guiado del UGV en LLA (MANUAL, HOLD, AUTO y RTL).
%   >> startup_grifo
%   >> crear_modelo_guiado
%   Después pulsa Run, o ejecuta simular_guiado (dibuja la misión y calcula el error).
%
%   El guiado y el control son dos subsistemas separados (atómicos, discretos a 100 Hz), como
%   guia_tick() y control() en la CPU0, para generar el C de cada uno por separado:
%
%                         Modo, Radio ──┐
%   Sensores ─med─▶ [Navegacion] ─nav─▶ [Guiado] ─ref─▶ [Control] ─act─▶ Actuadores ─u─▶ Planta
%      ▲  WP0, cfg_s       cfg_n          misión, Home   Gl, Gr, P                        │
%      └──── ZOH 0.01 ◀──── Integrador ◀──────────────────────────────────────────────────┘
%
%   · Guiado  (guiado_ugv.m):  modo, medidas, rc, WP, n_wp, home, origen, cfg → ref = [v_ref
%             wl_ref wr_ref delta_ref psi_ref xte dist_wp kappa wp_actual completa fuente_ref
%             sombra_x sombra_y]. Pasa la misión y el GPS a Tierra plana respecto de WP0.
%   · Control (control_ugv.m): ref, medidas, Gl, Gr, P → act = [pwm_l pwm_r (%) servo (µs)]
%   · Navegacion (navegacion_ugv.m): med, P, cfg_n, origen → nav = [wl wr lat lon psi v
%     rumbo_valido sesgo]. cfg_n(1): 0 la verdad, 1 como la CPU0 hoy, 2 EKF (por defecto).
%   · Sensores (sensores_ugv.m) y Actuadores son de la simulación: en la CPU0 son la lectura de
%     encoders, GPS e IMU y escribir_pwm(). Sensores da el GPS a 5 Hz con retardo y error, el
%     giróscopo con sesgo y ruido, y los encoders cuantizados (config_sensores.m); la planta
%     arranca en WP0 (origen).
%   · Modo (modo_sim) y Radio (rc_sim) vienen de escenario_guiado.m: 'auto', 'rtl' o 'manual'.
%   En AUTO y RTL la simulación se para sola al terminar (o a los 120 s).
%   Usa del workspace: P, p, Gl, Gr, WP, n_wp, origen, home, cfg, cfg_s, cfg_n, modo_sim, rc_sim y x0
%   (los crea startup_grifo).

mdl = 'ugv_guiado';
carpeta = fileparts(mfilename('fullpath'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
archivo = fullfile(carpeta, [mdl '.slx']);
if exist(archivo, 'file'), delete(archivo); end
rehash;
new_system(mdl);

% ------------------------------------------------------------------ Guiado y Control
subsistema(mdl, 'Guiado', {'modo', 'medidas', 'rc', 'WP', 'n_wp', 'home', 'origen', 'cfg'}, {'ref'}, ...
    sprintf(['function [ref, est_n] = guiado(modo, medidas, rc, WP, n_wp, home, origen, cfg, est, dt)\n' ...
             '%% Guiado MANUAL / HOLD / AUTO / RTL en LLA: ver ugv/guiado/guiado_ugv.m\n' ...
             '[ref, est_n] = guiado_ugv(modo, medidas, rc, WP, n_wp, home, origen, est, cfg, dt);\n']), ...
    '[2;0;0;0;-1;0;0;0]', [330 40 450 200]);
subsistema(mdl, 'Control', {'ref', 'medidas', 'Gl', 'Gr', 'P'}, {'act'}, ...
    sprintf(['function [act, est_n] = control(ref, medidas, Gl, Gr, P, est, dt)\n' ...
             '%% PID de las ruedas y servo: ver ugv/control/control_ugv.m\n' ...
             '[act, est_n] = control_ugv(ref, medidas, est, Gl, Gr, P, dt);\n']), ...
    '[0;0;0;1;0;0;0;1]', [560 60 680 180]);
add_block('simulink/Sources/From Workspace', [mdl '/Modo'], 'VariableName', 'modo_sim', ...
    'SampleTime', '0.01', 'Interpolate', 'off', 'Position', [210 20 280 45]);
add_block('simulink/Sources/From Workspace', [mdl '/Radio'], 'VariableName', 'rc_sim', ...
    'SampleTime', '0.01', 'Interpolate', 'off', 'Position', [210 220 280 245]);
try
    set_param([mdl '/Modo'],  'OutputAfterFinalValue', 'Holding final value');
    set_param([mdl '/Radio'], 'OutputAfterFinalValue', 'Holding final value');
catch
end
constante(mdl, 'WP',     'WP',     [230 90 270 110]);
constante(mdl, 'n_wp',   'n_wp',   [230 115 270 135]);
constante(mdl, 'home',   'home',   [230 140 270 160]);
constante(mdl, 'origen_g', 'origen', [230 165 270 185]);
constante(mdl, 'cfg',    'cfg',    [230 190 270 210]);
constante(mdl, 'Gl',     'Gl',   [480 120 520 140]);
constante(mdl, 'Gr',     'Gr',   [480 145 520 165]);
constante(mdl, 'P_ctrl', 'P',    [480 170 520 190]);

% ------------------------------------------------------------------ Simulación: actuadores, planta, sensores
funcion(mdl, 'Actuadores', sprintf(['function u = actuadores(act)\n' ...
    '%% Como escribir_pwm() de la CPU0: %% -> milesimas. Sin freno y bateria nominal.\n' ...
    'u = [act(1:2) * 10; act(3); 0; 0; 0];\n']), [720 70 800 110]);
funcion(mdl, 'Planta', sprintf(['function [destado, salida] = planta(u, estado, P)\n' ...
    '%% Planta del UGV: ver ugv/modelos/modelo_rover.m\n' ...
    '[destado, salida] = modelo_rover(u, estado, P);\n']), [840 60 960 200]);
add_block('simulink/Sources/Constant', [mdl '/P'], 'Value', 'P', 'Position', [770 210 810 230]);
add_block('simulink/Continuous/Integrator', [mdl '/Integrador'], 'Position', [1010 80 1050 120]);
set_param([mdl '/Integrador'], 'InitialCondition', 'x0');
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Muestreo'], 'SampleTime', '0.01', ...
    'Position', [600 300 640 330], 'Orientation', 'left');
subsistema(mdl, 'Sensores', {'x', 'P', 'cfg_s', 'origen'}, {'med'}, ...
    sprintf(['function [med, est_n] = sensores(x, P, cfg_s, origen, est, dt)\n' ...
             '%% Encoders, GPS (5 Hz, retardo, error) y giroscopo: ver ugv/modelos/sensores_ugv.m\n' ...
             '[med, est_n] = sensores_ugv(x, P, cfg_s, origen, est, dt);\n']), ...
    'sensores_estado0(cfg_s)', [-120 60 0 180]);
constante(mdl, 'P_sens', 'P',      [-220 100 -180 120]);
constante(mdl, 'cfg_s',  'cfg_s',  [-220 125 -180 145]);
constante(mdl, 'origen', 'origen', [-220 150 -180 170]);
subsistema(mdl, 'Navegacion', {'med', 'P', 'cfg_n', 'origen'}, {'nav'}, ...
    sprintf(['function [nav, est_n] = navegacion(med, P, cfg_n, origen, est, dt)\n' ...
             '%% Posicion, rumbo y velocidad estimados: ver ugv/modelos/navegacion_ugv.m\n' ...
             '[nav, est_n] = navegacion_ugv(med, P, cfg_n, origen, est, dt);\n']), ...
    'navegacion_estado0()', [100 60 220 180]);
constante(mdl, 'P_nav', 'P',     [40 120 70 140]);
constante(mdl, 'cfg_n', 'cfg_n', [40 145 70 165]);
constante(mdl, 'origen_n', 'origen', [40 170 70 190]);

% Monitor y fin de la misión
funcion(mdl, 'Monitor', sprintf(['function [mon, fin] = monitor(ref, medidas, x, modo, med)\n' ...
    '%% [v_ref v psi_ref psi delta_ref delta_real xte dist_wp wp_actual completa modo sombra_x sombra_y\n' ...
    '%%  psi_real err_pos_nav err_rumbo_nav]   (medidas = nav; med = sensores, con la verdad en 9:12)\n' ...
    'e = lla_a_ne([med(9) med(10)], [medidas(3) medidas(4)]);\n' ...
    'mon = [ref(1); medidas(6); ref(5); medidas(5); ref(4); x(3) * 180 / pi; ref(6); ref(7); ref(9); ref(10); modo; ref(12); ref(13); ...\n' ...
    '       med(11); sqrt(e(1)^2 + e(2)^2); mod(medidas(5) - med(11) + 180, 360) - 180];\n' ...
    '%% Para al terminar AUTO o RTL (en MANUAL sigue hasta StopTime)\n' ...
    'fin = double(modo ~= 0 && ref(10) >= 0.5 && abs(medidas(6)) < 0.02);\n']), [560 400 660 480]);
add_block('simulink/Sinks/Stop Simulation', [mdl '/Fin_mision'], 'Position', [720 450 750 470]);
add_block('simulink/Sinks/To Workspace', [mdl '/Salida'], 'VariableName', 'salida_sim', ...
    'SaveFormat', 'Timeseries', 'Position', [1010 170 1110 200]);
add_block('simulink/Sinks/To Workspace', [mdl '/Registro'], 'VariableName', 'gnc_sim', ...
    'SaveFormat', 'Timeseries', 'Position', [720 390 820 420]);
add_block('simulink/Signal Routing/Demux', [mdl '/MonDemux'], 'Outputs', '16', ...
    'Position', [720 500 725 720]);
add_block('simulink/Signal Routing/Demux', [mdl '/SalDemux'], 'Outputs', '10', ...
    'Position', [1150 200 1155 440]);
add_block('simulink/Sinks/Scope', [mdl '/Velocidad'],         'NumInputPorts', '2', 'Position', [880 500 920 540]);
add_block('simulink/Sinks/Scope', [mdl '/Rumbo'],             'NumInputPorts', '3', 'Position', [880 560 920 600]);
add_block('simulink/Sinks/Scope', [mdl '/Error_navegacion'],  'NumInputPorts', '2', 'Position', [880 740 920 780]);
add_block('simulink/Sinks/Scope', [mdl '/Angulo_ruedas'],     'NumInputPorts', '2', 'Position', [880 620 920 660]);
add_block('simulink/Sinks/Scope', [mdl '/Error_transversal'], 'NumInputPorts', '1', 'Position', [880 680 920 710]);
add_block('simulink/Sinks/XY Graph', [mdl '/Trayectoria'], 'Position', [1250 300 1290 360]);

% ------------------------------------------------------------------ Conexiones
conectar(mdl, 'Modo/1', 'Guiado/1', 'modo');
unir(mdl, 'Modo/1', 'Monitor/4');
conectar(mdl, 'Sensores/1', 'Navegacion/1', 'med (sensores)');
unir(mdl, 'Sensores/1', 'Monitor/5');
unir(mdl, 'P_nav/1', 'Navegacion/2');
unir(mdl, 'cfg_n/1', 'Navegacion/3');
unir(mdl, 'origen_n/1', 'Navegacion/4');
conectar(mdl, 'Navegacion/1', 'Guiado/2', 'nav');
unir(mdl, 'Navegacion/1', 'Control/2');
unir(mdl, 'Navegacion/1', 'Monitor/2');
conectar(mdl, 'Radio/1', 'Guiado/3', 'rc: CH1 CH3 sentido perdida');
unir(mdl, 'WP/1', 'Guiado/4');
unir(mdl, 'n_wp/1', 'Guiado/5');
unir(mdl, 'home/1', 'Guiado/6');
unir(mdl, 'origen_g/1', 'Guiado/7');
unir(mdl, 'cfg/1', 'Guiado/8');
conectar(mdl, 'Guiado/1', 'Control/1', 'ref (guiado)');
unir(mdl, 'Guiado/1', 'Monitor/1');
unir(mdl, 'Gl/1', 'Control/3');
unir(mdl, 'Gr/1', 'Control/4');
unir(mdl, 'P_ctrl/1', 'Control/5');
conectar(mdl, 'Control/1', 'Actuadores/1', 'act: pwm_l pwm_r servo');
conectar(mdl, 'Actuadores/1', 'Planta/1', 'u');
unir(mdl, 'P/1', 'Planta/3');
conectar(mdl, 'Planta/1', 'Integrador/1', 'destado');
conectar(mdl, 'Integrador/1', 'Planta/2', 'estado');
unir(mdl, 'Integrador/1', 'Muestreo/1');
conectar(mdl, 'Muestreo/1', 'Sensores/1', 'estado muestreado');
unir(mdl, 'Muestreo/1', 'Monitor/3');
unir(mdl, 'P_sens/1', 'Sensores/2');
unir(mdl, 'cfg_s/1', 'Sensores/3');
unir(mdl, 'origen/1', 'Sensores/4');
conectar(mdl, 'Planta/2', 'Salida/1', 'salida');
unir(mdl, 'Planta/2', 'SalDemux/1');
conectar(mdl, 'Monitor/1', 'Registro/1', 'mon');
unir(mdl, 'Monitor/1', 'MonDemux/1');
conectar(mdl, 'Monitor/2', 'Fin_mision/1', 'fin');

conectar(mdl, 'MonDemux/1', 'Velocidad/1', 'v_ref (m/s)');
conectar(mdl, 'MonDemux/2', 'Velocidad/2', 'v (m/s)');
conectar(mdl, 'MonDemux/3', 'Rumbo/1', 'psi_ref (°)');
conectar(mdl, 'MonDemux/4', 'Rumbo/2', 'psi estimado (°)');
conectar(mdl, 'MonDemux/14', 'Rumbo/3', 'psi real (°)');
conectar(mdl, 'MonDemux/15', 'Error_navegacion/1', 'error posicion (m)');
conectar(mdl, 'MonDemux/16', 'Error_navegacion/2', 'error rumbo (°)');
conectar(mdl, 'MonDemux/5', 'Angulo_ruedas/1', 'delta_ref (°)');
conectar(mdl, 'MonDemux/6', 'Angulo_ruedas/2', 'delta real (°)');
conectar(mdl, 'MonDemux/7', 'Error_transversal/1', 'xte (m, + derecha)');
for k = 8:13, terminar(mdl, sprintf('MonDemux/%d', k), sprintf('T_mon%d', k)); end
conectar(mdl, 'SalDemux/6', 'Trayectoria/1', 'este (m)');
conectar(mdl, 'SalDemux/5', 'Trayectoria/2', 'norte (m)');
for k = [1:4 7:10], terminar(mdl, sprintf('SalDemux/%d', k), sprintf('T_sal%d', k)); end

for sc = {'Velocidad', 'Rumbo', 'Angulo_ruedas', 'Error_transversal', 'Error_navegacion'}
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
    'if ~exist(''WP'', ''var'') || ~exist(''origen'', ''var'') || ~exist(''home'', ''var''), [WP, n_wp, origen, home] = mision_ejemplo(); end\n' ...
    'if ~exist(''modo_sim'', ''var'') || ~exist(''rc_sim'', ''var''), [modo_sim, rc_sim] = escenario_guiado(); end\n' ...
    'if ~exist(''cfg'', ''var'') || numel(cfg) < 13, cfg = config_guiado(); end\n' ...
    'if ~exist(''cfg_s'', ''var''), cfg_s = config_sensores(); end\n' ...
    'if ~exist(''cfg_n'', ''var''), cfg_n = config_navegacion(); end\n' ...
    'if ~exist(''x0'', ''var''), x0 = zeros(6, 1); end\n']));
try, Simulink.BlockDiagram.arrangeSystem(mdl); catch, end

save_system(mdl, archivo);
open_system(mdl);
fprintf('Creado %s\n', archivo);
end

% ---------------------------------------------------------------------------------------
function subsistema(mdl, nombre, entradas, salidas, codigo, ic, pos)
% Subsistema atómico: entradas → MATLAB Function 'f' → salidas, con su estado en un Unit Delay
% (última entrada y última salida de 'f') y dt = 0.01 dentro.
s = [mdl '/' nombre];
add_block('simulink/Ports & Subsystems/Subsystem', s, 'Position', pos);
delete_line(s, 'In1/1', 'Out1/1');
delete_block([s '/In1']);
delete_block([s '/Out1']);
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/f'], 'Position', [200 40 340 220]);
fijar_codigo(s, 'f', codigo);
ne = numel(entradas);  ns = numel(salidas);
for i = 1:ne
    add_block('simulink/Sources/In1', [s '/' entradas{i}], 'Position', [40 40 + 40 * i 70 54 + 40 * i]);
    add_line(s, [entradas{i} '/1'], sprintf('f/%d', i), 'autorouting', 'on');
end
for i = 1:ns
    add_block('simulink/Sinks/Out1', [s '/' salidas{i}], 'Position', [420 40 + 40 * i 450 54 + 40 * i]);
    add_line(s, sprintf('f/%d', i), [salidas{i} '/1'], 'autorouting', 'on');
end
add_block('simulink/Discrete/Unit Delay', [s '/Estado'], 'SampleTime', '0.01', ...
    'Position', [250 260 290 290], 'Orientation', 'left');
try, set_param([s '/Estado'], 'InitialCondition', ic);
catch, set_param([s '/Estado'], 'X0', ic); end
add_line(s, sprintf('f/%d', ns + 1), 'Estado/1', 'autorouting', 'on');
add_line(s, 'Estado/1', sprintf('f/%d', ne + 1), 'autorouting', 'on');
add_block('simulink/Sources/Constant', [s '/dt'], 'Value', '0.01', 'Position', [40 300 80 320]);
add_line(s, 'dt/1', sprintf('f/%d', ne + 2), 'autorouting', 'on');
set_param(s, 'TreatAsAtomicUnit', 'on');
end

function funcion(mdl, nombre, codigo, pos)
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/' nombre], 'Position', pos);
fijar_codigo(mdl, nombre, codigo);
end

function fijar_codigo(sistema, bloque, codigo)
raiz = sfroot;
b = raiz.find('-isa', 'Stateflow.EMChart', 'Path', [sistema '/' bloque]);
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
