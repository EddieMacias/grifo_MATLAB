function ref_dir = referencias_direccion(dir_var, v_avance)
%REFERENCIAS_DIRECCION  Consignas de prueba (20 s a 100 Hz) para ugv_pid_direccion.slx.
%   ref_dir = referencias_direccion(dir_var, v_avance)
%   dir_var   DIRVARIABLE: 0 rumbo (por defecto), 1 guiñada, 2 ángulo de ruedas
%   v_avance  velocidad de avance en m/s (por defecto 1.0): el 'aux' de la pestaña Sintonización
%   Escalones: 0-2 s recto · 2-8 s a la derecha · 8-14 s vuelta a 0 · 14-20 s a la izquierda.
%     rumbo ±90° · guiñada ±30 °/s · ángulo de ruedas ±15°
%   Columnas: [consigna, v_avance]

if nargin < 1, dir_var = 0; end
if nargin < 2, v_avance = 1.0; end
amp = [90 30 15];
a = amp(min(max(round(dir_var), 0), 2) + 1);
t = (0:0.01:20)';
r = zeros(size(t));
r(t >= 2 & t < 8) = a;
r(t >= 14) = -a;
ref_dir = timeseries([r, v_avance * ones(size(t))], t, 'Name', 'ref_dir');
end
