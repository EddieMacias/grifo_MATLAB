function u_sim = entradas_escalones()
%ENTRADAS_ESCALONES  Entradas de prueba (12 s a 100 Hz) para ugv_planta.slx.
%   Mismo escenario que prueba_modelo_rover.m:
%   0-2 s recto a 600 ‰ · 2-5 s servo a 1700 µs (derecha) · 5-6 s centro ·
%   6-8 s PWM 0 y freno de 2 m/s² · 8-10 s marcha atrás a -400 ‰ · 10-12 s parado.
%   Columnas: [PWM_izq PWM_der servo_us freno_izq freno_der V_bat] (V_bat = 0: nominal)

t = (0:0.01:12)';
U = zeros(numel(t), 6);
U(:, 3) = 1500;
U(t < 6, 1:2) = 600;
U(t >= 2 & t < 5, 3) = 1700;
U(t >= 6 & t < 8, 4:5) = 2.0;
U(t >= 8 & t < 10, 1:2) = -400;
u_sim = timeseries(U, t, 'Name', 'u_sim');
end
