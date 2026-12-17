function exportar_c_ugv(destino)
%EXPORTAR_C_UGV  Genera el C de Navegación, Guiado y Control para la CPU0 de la Zybo.
%
%   exportar_c_ugv                          deja el C en  generado/ugv_gnc  (dentro de grifo_MATLAB)
%   exportar_c_ugv('C:\proyectos\GRIFO_Zynq')   además lo copia a  sdk/src/cpu0/generado
%
%   Genera UNA biblioteca (gnc_ugv) con tres funciones de entrada, las mismas que corren
%   dentro de los subsistemas de ugv_guiado.slx:
%       navegacion_ugv   EKF            (sustituirá a fusion_cpu0.c)
%       guiado_ugv       modos y pure pursuit
%       control_ugv      PID de las ruedas y servo
%   dt = 0,01 s queda fijo (100 Hz, el FIT de la CPU0) y desaparece de las firmas.
%
%   Pasos:
%     1) MEX con la misma configuración y verificar_c_ugv: el C hace lo mismo que el .m.
%     2) Embedded Coder para ARM Cortex-A (C89, sin malloc, sin Inf/NaN).
%     3) Copia solo los .c y .h que necesita el SDK 2014.4.
%   No se toca nada del C generado a mano: los cambios se hacen en el .m y se regenera.

if nargin < 1, destino = ''; end
raiz = fileparts(fileparts(fileparts(mfilename('fullpath'))));   % carpeta de grifo_MATLAB
if ~exist('guiado_ugv', 'file'), run(fullfile(raiz, 'startup_grifo.m')); end
if ~license('test', 'MATLAB_Coder'), error('Hace falta MATLAB Coder'); end
ecoder = license('test', 'RTW_Embedded_Coder');

entradas = argumentos();
codigo = fullfile(raiz, 'codegen', 'ugv_gnc');        % codegen/ no se sube a git

% ------------------------------------------------------------ 1) MEX y verificación
fprintf('\n1/3  MEX de prueba ...\n');
cm = coder.config('mex');
cm.SaturateOnIntegerOverflow = false;
cm.IntegrityChecks = true;                             % detecta índices fuera de rango
cm.ResponsivenessChecks = false;
codegen('-config', cm, entradas{:}, '-o', 'gnc_ugv_mex', '-d', fullfile(codigo, 'mex'));
ok = verificar_c_ugv();
if ~ok
    error('El MEX no coincide con el .m: no se genera el C. Revisa el mensaje de arriba.');
end

% ------------------------------------------------------------ 2) C para el Cortex-A9
fprintf('\n2/3  C para la CPU0 (%s) ...\n', ifelse(ecoder, 'Embedded Coder', 'MATLAB Coder'));
if ecoder
    cfg = coder.config('lib', 'ecoder', true);
else
    cfg = coder.config('lib');
end
cfg.TargetLang = 'C';
cfg.GenCodeOnly = true;                     % lo compila el SDK, no MATLAB
cfg.GenerateMakefile = false;
cfg.SupportNonFinite = false;               % sin rt_nonfinite ni rtInf / rtNaN
cfg.DynamicMemoryAllocation = 'Off';        % nada de malloc en bare-metal
cfg.SaturateOnIntegerOverflow = false;
cfg.FilePartitionMethod = 'MapMFileToCFile';   % un .c por cada .m: fácil de leer
cfg.GenerateReport = true;
cfg.GenerateComments = true;
cfg.MATLABSourceComments = true;            % el .m original como comentario junto a su C
probar(cfg, 'TargetLangStandard', 'C89/C90 (ANSI)');   % lo que compila el gcc del SDK 2014.4
probar(cfg, 'GenerateExampleMain', 'DoNotGenerate');
if ~probar(cfg.HardwareImplementation, 'ProdHWDeviceType', 'ARM Compatible->ARM Cortex-A')
    probar(cfg.HardwareImplementation, 'ProdHWDeviceType', 'ARM Compatible->ARM Cortex');
end
if ecoder
    probar(cfg, 'CodeReplacementLibrary', 'None');
    probar(cfg, 'IndentSize', 4);
end
codegen('-config', cfg, entradas{:}, '-o', 'gnc_ugv', '-d', fullfile(codigo, 'lib'), '-report');

% ------------------------------------------------------------ 3) Copiar los fuentes
fprintf('\n3/3  Copiando los fuentes ...\n');
salidas = {fullfile(raiz, 'generado', 'ugv_gnc')};
if ~isempty(destino)
    zynq = fullfile(destino, 'sdk', 'src', 'cpu0');
    if ~exist(zynq, 'dir')
        error('No encuentro %s: pasa la carpeta raíz de GRIFO_Zynq', zynq);
    end
    salidas{end + 1} = fullfile(zynq, 'generado');
end
fuentes = [dir(fullfile(codigo, 'lib', '*.c')); dir(fullfile(codigo, 'lib', '*.h'))];
for k = 1:numel(salidas)
    d = salidas{k};
    if exist(d, 'dir'), delete(fullfile(d, '*.c')); delete(fullfile(d, '*.h')); else, mkdir(d); end
    for f = fuentes'
        copyfile(fullfile(f.folder, f.name), d);
    end
    fprintf('     %d archivos en %s\n', numel(fuentes), d);
end
fprintf(['\nListo. En la CPU0 llama una vez a gnc_ugv_initialize() y cada 10 ms a\n' ...
         'navegacion_ugv(), guiado_ugv() y control_ugv(): las firmas exactas están en\n' ...
         'navegacion_ugv.h, guiado_ugv.h y control_ugv.h. Informe: codegen/ugv_gnc/lib/html\n']);
end

% ---------------------------------------------------------------------------------
function e = argumentos()
% Tipos de cada entrada, tomados de la configuración real (así los tamaños no se desfasan
% si cambia algún vector). Solo cuentan el tipo y el tamaño, no los valores.
[P, ~] = parametros_ugv();
[Gl, Gr] = ganancias_ugv();
cfg = config_guiado();
cfg_n = config_navegacion();
[WP, ~, origen, home] = mision_ejemplo('cuadrado');
dt = coder.Constant(0.01);
med = zeros(12, 1);  nav = zeros(8, 1);  ref = zeros(13, 1);  rc = zeros(4, 1);
e = { ...
    'navegacion_ugv', '-args', {med, P, cfg_n, origen, navegacion_estado0(), dt}, ...
    'guiado_ugv',     '-args', {0, nav, rc, WP, 0, home, origen, zeros(8, 1), cfg, dt}, ...
    'control_ugv',    '-args', {ref, nav, zeros(8, 1), Gl, Gr, P, dt}};
end

function ok = probar(obj, campo, valor)
% Algunas opciones cambian de nombre entre versiones de MATLAB: si no existe, se avisa y sigue
ok = true;
try
    obj.(campo) = valor;
catch
    ok = false;
    fprintf('     (opción %s = %s no disponible en esta versión: se deja la de defecto)\n', ...
            campo, mat2str(valor));
end
end

function s = ifelse(c, a, b)
if c, s = a; else, s = b; end
end
