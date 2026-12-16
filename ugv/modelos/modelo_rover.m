function [destado, salida] = modelo_rover(u, estado, P)
%MODELO_ROVER  Planta del UGV GRIFO: 2 motores traseros (MDD10A) + dirección Ackermann (servo S3102).
%#codegen
%
% Entradas
%   u      = [PWM_izq; PWM_der; servo_us; freno_izq; freno_der; V_bat]
%            PWM con signo en milésimas, -1000..+1000 (como la CPU0 lo escribe al MDD10A;
%            + = adelante). freno_* = desaceleración extra en m/s^2 (0 = sin frenado).
%            V_bat = voltaje que llega al MDD10A, en V (0 = usar V_nom).
%   estado = [v_izq; v_der; delta; x; y; psi]
%            m/s, m/s, rad (+ = derecha), m (norte), m (este), rad (horario desde el norte)
%   P      = ver parametros_ugv.m (16 valores)
%
% Salidas
%   destado = derivadas de estado, para un bloque Integrator (o integración en un script)
%   salida  = [v_izq; v_der; v; omega; x; y; psi; delta; w_rueda_izq; w_rueda_der]
%             psi envuelto a 0..2*pi; w_rueda_* en rad/s (lo que miden los encoders)
%
% Modelo: cada motor es de primer orden hacia una velocidad proporcional al PWM (con zona
% muerta y escalada por el voltaje); el servo es de primer orden con límite de velocidad y
% ángulos máximos distintos a cada lado; el movimiento es la cinemática de bicicleta con la
% velocidad media del eje trasero. Sin deslizamiento lateral (válido por debajo de ~3 m/s).
%
% Acople entre las ruedas traseras (diferencial): en una curva cada rueda debería girar a
%   v_izq_cin = v + omega·VIA/2,  v_der_cin = v − omega·VIA/2.
% Si los motores no las llevan a esas velocidades, las ruedas arrastran:
%   · la diferencia de velocidad empuja el giro: omega = (1−c)·v/L·tan(δ) + c·(v_izq−v_der)/VIA
%     (c = acople_traccion; con las dos ruedas iguales el UGV gira menos de lo que pide el servo)
%   · y el suelo frena o acelera cada rueda hacia su velocidad cinemática (k_arrastre, 1/s),
%     una carga que el PID de cada motor tiene que vencer.
% Con acople_traccion = 0 y k_arrastre = 0 vuelve a ser la bicicleta pura.

PWM_MAX      = 1000.0;
SERVO_MIN_US = 1000.0;
SERVO_MAX_US = 2000.0;
V_FRENO      = 0.05;   % m/s: el freno se suaviza cerca de 0 para no oscilar

% Parámetros
tau_motor       = max(P(1), 0.001);
tau_servo       = max(P(2), 0.001);
rate_steer      = P(3) * pi / 180.0;
delta_max_izq   = abs(P(4)) * pi / 180.0;
delta_max_der   = abs(P(5)) * pi / 180.0;
L               = max(P(6), 0.01);
V_MAX           = P(7);
bias_us         = P(8);
servo_travel_us = max(P(9), 1.0);
% P(10) (Ts) ya no se usa: se deja para no mover los índices
radio_rueda     = max(P(11), 0.001) / 2.0;
pwm_muerto      = min(max(P(12), 0.0), PWM_MAX - 1.0);
V_nom           = max(P(13), 0.1);
via             = max(P(14), 0.01);
acople          = min(max(P(15), 0.0), 1.0);
k_arrastre      = max(P(16), 0.0);

% Voltaje: la velocidad sin carga del motor es proporcional a su voltaje
if u(6) > 0.0
    k_bat = u(6) / V_nom;
else
    k_bat = 1.0;
end

% Velocidad objetivo de cada rueda (con signo y zona muerta)
v_izq_obj = vel_objetivo(u(1), pwm_muerto, PWM_MAX, V_MAX) * k_bat;
v_der_obj = vel_objetivo(u(2), pwm_muerto, PWM_MAX, V_MAX) * k_bat;

% Motor de primer orden + freno opuesto al movimiento (no depende del paso del solver)
a_freno_izq = max(u(4), 0.0);
a_freno_der = max(u(5), 0.0);
dv_izq = (v_izq_obj - estado(1)) / tau_motor - a_freno_izq * tanh(estado(1) / V_FRENO);
dv_der = (v_der_obj - estado(2)) / tau_motor - a_freno_der * tanh(estado(2) / V_FRENO);

% Giro: Ackermann (servo) + diferencia de velocidad de las ruedas traseras
v     = (estado(1) + estado(2)) / 2.0;
omega = (1.0 - acople) * (v / L) * tan(estado(3)) + acople * (estado(1) - estado(2)) / via;

% Arrastre: el suelo lleva cada rueda hacia la velocidad que le toca en esa curva
dv_izq = dv_izq - k_arrastre * (estado(1) - (v + omega * via / 2.0));
dv_der = dv_der - k_arrastre * (estado(2) - (v - omega * via / 2.0));

% Servo: pulso -> ángulo objetivo (lados asimétricos)
servo_center_us = 1500.0 + bias_us;
servo_us        = min(max(u(3), SERVO_MIN_US), SERVO_MAX_US);
servo_offset_us = min(max(servo_us - servo_center_us, -servo_travel_us), servo_travel_us);
if servo_offset_us < 0.0
    delta_obj = (servo_offset_us / servo_travel_us) * delta_max_izq;
else
    delta_obj = (servo_offset_us / servo_travel_us) * delta_max_der;
end
ddelta = (delta_obj - estado(3)) / tau_servo;
ddelta = min(max(ddelta, -rate_steer), rate_steer);

destado = [dv_izq; dv_der; ddelta; v * cos(estado(6)); v * sin(estado(6)); omega];

% Salidas, con lo que medirían los encoders
w_rueda_izq = estado(1) / radio_rueda;
w_rueda_der = estado(2) / radio_rueda;
psi = mod(estado(6), 2.0 * pi);
salida = [estado(1); estado(2); v; omega; estado(4); estado(5); psi; estado(3); ...
          w_rueda_izq; w_rueda_der];
end

function v = vel_objetivo(pwm, muerto, PWM_MAX, V_MAX)
p = min(max(pwm, -PWM_MAX), PWM_MAX);
m = max(abs(p) - muerto, 0.0) / (PWM_MAX - muerto);
v = sign(p) * m * V_MAX;
end
