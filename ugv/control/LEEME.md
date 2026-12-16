# ugv/control · Controladores → código C para la CPU0

El PID que diseñes aquí se genera en C (Simulink Coder / Embedded Coder, target `ert.tlc`) y se
llama desde `control()` en `GRIFO_Zynq/sdk/src/cpu0/main_cpu0.c`, **a 100 Hz**.

## Interfaz con la CPU0 (`mavlink/estado_ugv.h` de GRIFO_Zynq)

| Entra al control | Campo | Unidad |
|---|---|---|
| Referencias de rueda | `guiado.guiado_ruedaR_ref_out`, `guiado_ruedaL_ref_out` | rad/s |
| Velocidad de las ruedas (encoders) | `motores.wr`, `motores.wl` | rad/s |
| Rumbo de referencia / medido | `guiado.guiado_heading_ref_out`, `fusion.rumbo_fusionado` | ° (0..360) |
| Ángulo de dirección pedido por el guiado | `control.delta_ref` | ° (+ = derecha) |
| Ganancias | `ganancias.rueda_l`, `rueda_r`, `direccion` (`kp, ki, kd, imax, omax`) | ICD 7 |

| Sale del control | Campo | Unidad |
|---|---|---|
| PWM de cada rueda | `control.control_ruedaR_pwm_out`, `control_ruedaL_pwm_out` | % con signo (−100..100) |
| Servo | `control.control_heading_pwm_out` | µs |

La CPU0 multiplica el PWM por 10 (‰) y por la compensación de voltaje (`MOTORVNOM`), aplica las
inversiones y lo escribe al MDD10A. El modelo `modelo_rover` recibe ese mismo PWM en ‰.

## Ajustes de la generación de código (Vivado/SDK 2014.4, Cortex-A9)

- *Hardware Implementation:* ARM Compatible → ARM Cortex-A (32 bits, little-endian).
- *Code Generation:* `ert.tlc`, interfaz de función reutilizable, sin `malloc`, `single` en lugar de `double`.
- El C generado va a `GRIFO_Zynq/sdk/src/cpu0/` (no lo subas aquí: está en `.gitignore`).
- Forma del PID (ICD 4.10): derivada sobre la medida y anti-windup por recorte, para que coincida
  con el simulador de la pestaña Sintonización de GRIFO.
