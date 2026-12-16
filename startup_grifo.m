% STARTUP_GRIFO  Añade las carpetas de grifo_MATLAB al path de MATLAB.
%   Ejecútalo una vez al abrir MATLAB en esta carpeta:  >> startup_grifo
raiz = fileparts(mfilename('fullpath'));
addpath(fullfile(raiz, 'comun'));
addpath(fullfile(raiz, 'ugv', 'modelos'));
addpath(fullfile(raiz, 'ugv', 'scripts'));
addpath(fullfile(raiz, 'ugv', 'control'));
addpath(fullfile(raiz, 'ugv', 'simulink'));
fprintf('grifo_MATLAB listo (%s)\n', raiz);
