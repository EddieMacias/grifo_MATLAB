function [z, semilla] = randn_grifo(semilla)
%RANDN_GRIFO  Número aleatorio normal (media 0, σ 1) con generador propio y reproducible.
%#codegen
%   [z, semilla] = randn_grifo(semilla)    semilla: entero 1..2^31-2 que se guarda en el estado
%   Park-Miller (16807) + Box-Muller. Va dentro del estado de los bloques, así la misma semilla
%   da siempre el mismo ruido, en MATLAB, en Simulink y en Octave.
m = 2147483647;
semilla = mod(16807 * semilla, m);  u1 = semilla / m;
semilla = mod(16807 * semilla, m);  u2 = semilla / m;
z = sqrt(-2 * log(max(u1, 1e-12))) * cos(2 * pi * u2);
end
