function [WP, n_wp] = mision_ejemplo(nombre)
%MISION_EJEMPLO  Misiones de prueba en metros locales (norte, este) respecto de Home.
%   [WP, n_wp] = mision_ejemplo('cuadrado')   cuadrado de 10 m, giros a la derecha (por defecto)
%   [WP, n_wp] = mision_ejemplo('zigzag')     giros a izquierda y derecha, tramos de 8 m
%   [WP, n_wp] = mision_ejemplo('ocho')       un ocho de 12 m: curvas en los dos sentidos
%   WP (20×3): [norte este radio_llegada]; WP(1,:) = Home (0, 0). Filas sin usar a 0.
%   Radio 0 = RADIOWP. El tamaño fijo (20 filas) es para Simulink y la generación de código.

if nargin < 1, nombre = 'cuadrado'; end
switch lower(nombre)
    case 'cuadrado'
        P = [0 0; 10 0; 10 10; 0 10; 0 0];
    case 'zigzag'
        P = [0 0; 8 0; 8 6; 16 6; 16 0; 24 0];
    case 'ocho'
        P = [0 0; 6 3; 12 0; 6 -3; 0 0; -6 3; -12 0; -6 -3; 0 0];
    otherwise
        error('Misión desconocida: %s (cuadrado, zigzag u ocho)', nombre);
end
n_wp = size(P, 1);
WP = zeros(20, 3);
WP(1:n_wp, 1:2) = P;
end
