function ref_sim = referencias_ruedas(radio)
%REFERENCIAS_RUEDAS  Consignas de prueba (14 s a 100 Hz) para ugv_pid_ruedas.slx.
%   ref_sim = referencias_ruedas(radio)     radio de la rueda en m (por defecto 0.055)
%   Las dos ruedas con la misma consigna (en m/s de la rueda):
%   0-1 s parado · 1-5 s 1.0 m/s · 5-8 s 2.0 m/s · 8-11 s marcha atrás a -0.8 m/s · 11-14 s parado.
%   Perturbación: de 6 a 7 s la rueda derecha frena con 1 m/s² (como una carga o una cuesta).
%   Columnas: [wl_ref wr_ref (rad/s) servo_us freno_izq freno_der (m/s²)]

if nargin < 1, radio = 0.055; end
t = (0:0.01:14)';
v = zeros(size(t));
v(t >= 1 & t < 5)  = 1.0;
v(t >= 5 & t < 8)  = 2.0;
v(t >= 8 & t < 11) = -0.8;

R = zeros(numel(t), 5);
R(:, 1) = v / radio;
R(:, 2) = v / radio;
R(:, 3) = 1500;
R(t >= 6 & t < 7, 5) = 1.0;
ref_sim = timeseries(R, t, 'Name', 'ref_sim');
end
