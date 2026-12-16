function servo_us = delta_a_servo(delta, centro_us, recorrido_us, delta_max_izq, delta_max_der)
%DELTA_A_SERVO  Ángulo de rueda (°, + = derecha) → pulso del servo (µs).
%#codegen
%   Lo contrario de lo que hace modelo_rover con el pulso. Como el giro a la izquierda llega
%   menos lejos (ANGULOIZQ < ANGULODER), cada lado tiene su escala. Recorta a 1000..2000 µs.
%   centro_us = PWMCENTRO (1500), recorrido_us = 500.

if delta < 0
    off = delta / delta_max_izq * recorrido_us;
else
    off = delta / delta_max_der * recorrido_us;
end
servo_us = min(max(centro_us + off, 1000), 2000);
end
