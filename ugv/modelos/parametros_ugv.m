function [P, p] = parametros_ugv()
%PARAMETROS_UGV  Parámetros del UGV GRIFO para modelo_rover.m.
%   [P, p] = parametros_ugv()  devuelve el vector P (16 valores, en el orden que espera
%   modelo_rover) y la estructura p con los mismos valores por nombre.
%
% Los nombres entre [] son los parámetros de GRIFO (ICD sección 7). Los marcados como
% "estimado" hay que medirlos en la mesa (ver ugv/scripts/LEEME.md).

p.tau_motor        = 0.15;    % s       estimado: escalón de PWM, 63 % de la velocidad final
p.tau_servo        = 0.05;    % s       estimado
p.rate_steer_deg_s = 180;     % °/s     [VELSERVO]
p.delta_max_izq    = 25;      % °       [ANGULOIZQ]  medido: ~5° menos que a la derecha
p.delta_max_der    = 30;      % °       [ANGULODER]
p.L                = 0.34;    % m       [BATALLA]
p.V_MAX            = 2.88;    % m/s     500 rpm × pi × 0.11 m, sin carga (con carga ~2.5)
p.bias_us          = 0;       % µs      [BIAS] en µs: desplazamiento del centro del servo
p.servo_travel_us  = 500;     % µs      1000..2000 µs alrededor de 1500
p.Ts               = 0.01;    % s       sin uso en el modelo (se mantiene el índice)
p.diametro_rueda   = 0.11;    % m       [RADIORUEDA] = 0.055
p.pwm_muerto       = 80;      % ‰       estimado: PWM mínimo con el que arranca la rueda
p.V_nom            = 12;      % V       voltaje nominal de los motores (12 V)
p.MOTORVNOM        = 0;       % V       compensación de la CPU0: 0 = apagada (motores por el LM2596)

p.via              = 0.233;   % m       [VIA] ancho de vía trasero
p.acople_traccion  = 0.3;     % 0..1    estimado: cuánto gira el UGV por la diferencia de las ruedas
p.k_arrastre       = 3;       % 1/s     estimado: cuánto frena el suelo a una rueda que arrastra

% Que el modelo no usa
p.encoder_cpv      = 679.2;   % cuentas ×4 por vuelta de rueda (ICD 10.3)

P = [p.tau_motor; p.tau_servo; p.rate_steer_deg_s; p.delta_max_izq; p.delta_max_der; ...
     p.L; p.V_MAX; p.bias_us; p.servo_travel_us; p.Ts; p.diametro_rueda; ...
     p.pwm_muerto; p.V_nom; p.via; p.acople_traccion; p.k_arrastre];
end
