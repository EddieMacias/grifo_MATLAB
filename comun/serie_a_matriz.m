function [t, Y] = serie_a_matriz(S)
%SERIE_A_MATRIZ  Convierte un timeseries de Simulink en t (N×1) y Y (N×canales).
%   Simulink guarda un vector columna (p. ej. 10×1) como Data de 10×1×N, y un vector
%   fila como N×10. Esta función devuelve siempre N filas × canales.
t = S.Time(:);
D = S.Data;
if ndims(D) == 3
    D = permute(D, [3 1 2]);          % 10×1×N  →  N×10×1
end
Y = reshape(D, numel(t), []);
end
