function s = navegacion_estado0()
%NAVEGACION_ESTADO0  Estado inicial de navegacion_ugv.m (vector de tamaño fijo, 42).
%   1..10  filtro complementario: [psi sesgo inicializado n_coinciden cog_ant ticks_parado - - - -]
%   11     EKF inicializado (llegó la primera época del GPS)
%   12     EKF ticks parado
%   13..17 EKF estado X = [x y psi v sesgo] (m, m, rad, m/s, rad/s)
%   18..42 EKF covarianza P (5×5, por columnas)
s = zeros(42, 1);
end
