# ugv/scripts · Pruebas y medidas

- `prueba_modelo_rover.m`: integra `modelo_rover` 12 s (recto, giro a la derecha, frenado, marcha
  atrás) y compara con los valores teóricos. Con los parámetros por defecto debe dar
  ~1,63 m/s a 600 ‰, 12° con 1700 µs y −1,00 m/s a −400 ‰ (comprobado con una réplica en Python;
  pendiente de ejecutar en MATLAB).

## Medir los parámetros "estimados" de `parametros_ugv.m`

Con el UGV levantado (ruedas al aire) y en TUNING desde la pestaña Sintonización de GRIFO, o con
un programa de prueba en la CPU0:

| Parámetro | Cómo |
|---|---|
| `pwm_muerto` | Sube el PWM de 10 en 10 ‰ desde 0: el primer valor que hace girar la rueda. Repite en las dos ruedas y en los dos sentidos |
| `tau_motor` | Escalón de 0 a 600 ‰: tiempo hasta el 63 % de la velocidad final (`wr`/`wl` del log, columna `RUE`) |
| `V_MAX` | PWM 1000 ‰ en el suelo, con carga: `v` de régimen (`CTL`) |
| `delta_max_izq/der` | Servo a 1000 y 2000 µs: ángulo de las ruedas con un transportador, o radio del círculo R → δ = atan(L / R) |
| `tau_servo`, `rate_steer` | Escalón de 1500 a 2000 µs grabado en video a 60 fps |

Con el log de la prueba: `log = leer_log_gu('LOG_00xx.TXT')`, y ajusta `parametros_ugv.m` hasta
que `prueba_modelo_rover` reproduzca las curvas.
