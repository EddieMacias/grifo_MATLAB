function s = sensores_estado0(cfg_s)
%SENSORES_ESTADO0  Estado inicial de sensores_ugv.m (vector de tamaño fijo, 212).
if nargin < 1, cfg_s = config_sensores(); end
NB = 50;
s = zeros(12 + 4 * NB, 1);
s(1) = max(1, mod(round(cfg_s(12)), 2147483646));
s(6) = 1;                                  % primera llamada
end
