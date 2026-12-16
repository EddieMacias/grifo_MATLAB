function [WP, n_wp, origen, home] = mision_ejemplo(nombre, origen)
%MISION_EJEMPLO  Misiones de prueba en coordenadas LLA alrededor de WP0.
%   [WP, n_wp, origen, home] = mision_ejemplo('cuadrado')   cuadrado de 10 m (por defecto)
%   [WP, n_wp, origen, home] = mision_ejemplo('zigzag')     giros a izquierda y derecha
%   [WP, n_wp, origen, home] = mision_ejemplo('ocho')       un ocho de 12 m
%   [...] = mision_ejemplo(nombre, origen)                  alrededor de otro WP0 [lat lon alt]
%   WP      (20×3) [lat lon radio_llegada]; WP(1,:) = WP0, el punto de salida. Filas sin usar a 0.
%           Radio 0 = RADIOWP. Tamaño fijo (20 filas) para Simulink y la generación de código.
%   origen  WP0 = [lat lon alt]: donde arranca el UGV (la planta empieza ahí, en 0, 0)
%   home    [lat lon radio_llegada]: destino del RTL. Por defecto, el mismo WP0.
%           Para otro Home:  home = [ne_a_lla(origen, -5, 3)' ]; home = [home(1:2) 0];

if nargin < 1 || isempty(nombre), nombre = 'cuadrado'; end
if nargin < 2 || isempty(origen), origen = [4.6097 -74.0817 2600]; end   % ejemplo: Bogotá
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
for i = 1:n_wp
    lla = ne_a_lla(origen, P(i, 1), P(i, 2));
    WP(i, 1:2) = lla(1:2)';
end
home = [origen(1:2) 0];
end
