# ugv/simulink · Planta en Simulink a 100 Hz

## Crear el modelo (una vez)

```matlab
startup_grifo
crear_modelo_ugv          % crea y abre ugv_planta.slx en esta carpeta
```

`ugv_planta.slx`: **Entradas** (From Workspace `u_sim`, sin interpolar, 0.01 s) → **Planta**
(MATLAB Function que llama a `modelo_rover`) → **Integrador** (6 estados, condición inicial `x0`),
realimentado a la Planta. La salida de 10 señales va a **Salida** (`salida_sim`).

Al pulsar **Run** se abren solos los scopes **Velocidad** (v_izq, v_der, v), **Ruedas** (rad/s) y
**Direccion_y_rumbo** (δ y ψ en grados). La trayectoria está en el bloque **Trayectoria**
(XY Graph: este en X, norte en Y); en las versiones recientes de MATLAB haz doble clic en él si
no se abre solo.

## Solver: paso fijo, ode4, 0.01 s (100 Hz)

*Modeling → Model Settings* (Ctrl+E) → **Solver**:

| Campo | Valor | Por qué |
|---|---|---|
| Type | **Fixed-step** | La CPU0 trabaja a paso fijo y la generación de código (Embedded Coder) lo exige |
| Solver | **ode4 (Runge-Kutta)** | Preciso con 0.01 s: las constantes de tiempo más rápidas son 0.05 s (servo) y 0.025 s (freno) |
| Fixed-step size | **0.01** | 100 Hz, el ritmo del bucle de control de la CPU0 |

`crear_modelo_ugv` ya lo deja así. **ode45 no sirve para esto:** es de paso variable (elige él
los pasos), así que no reproduce el muestreo de 100 Hz y no se puede generar código con él.
Para analizar solo la planta da resultados parecidos, pero usa ode4.

Si más adelante quieres la planta más fina que el control: paso fijo de 0.001 s y el
controlador en un subsistema con *Sample time* 0.01 (multirate).

## Simular

```matlab
simular_escalones                                   % 12 s de escalones (recto, giro, freno, atrás)

archivo = 'D:\logs\LOG_0007.TXT';                   % un log de la SD del rover
t_ini = 30;  t_fin = 90;                            % opcional: solo un tramo (s del log)
simular_desde_log                                   % mismas entradas que el rover; compara con lo medido
```

`simular_desde_log` le da al modelo **los PWM y pulsos de servo que escribió la CPU0**
(`$GURUE u_l/u_r`, `$GUCTL pwm_servo`, `$GUBAT`) y compara su respuesta con lo que **midió el
rover** (encoders, velocidad, rumbo fusionado y GPS), con el error RMS de cada magnitud. Así se
ajustan los parámetros de `parametros_ugv.m` hasta que el modelo se parezca al UGV real.

El log de `datos/ejemplos/` es **sintético**: sirve para comprobar que todo corre, pero no se
parece a la física real del UGV (no esperes que coincidan las curvas).

## PID de las ruedas en lazo cerrado (`ugv_pid_ruedas.slx`)

```matlab
startup_grifo
crear_modelo_pid_ruedas   % una vez: crea y abre ugv_pid_ruedas.slx
simular_pid_ruedas        % simula 14 s, escribe las métricas y dibuja referencia, medida y PWM
```

También puedes pulsar **Run** en el modelo: se abren los scopes **Rueda_izq**, **Rueda_der**
(referencia y medida, rad/s), **PWM** (%) y **Velocidad** (m/s).

- **Controlador** (discreto, 100 Hz): `controlador_ruedas` → dos `pid_rueda` con la forma del
  ICD 4.10, la misma del simulador de la pestaña Sintonización de GRIFO. Recibe rad/s (como la
  CPU0) pero el PID trabaja en m/s de rueda, para que `PIDLKP = 60` signifique lo mismo en GRIFO,
  en Simulink y en la Zynq.
- **Encoder:** la medida sale del estado del Integrador (sin lazo algebraico), pasa por un ZOH de
  0.01 s y se cuantiza con `p.encoder_cpv` (≈ 0.93 rad/s por cuenta a 100 Hz). Para verla sin
  cuantizar: `p.encoder_cpv = 0`.
- **Consignas** (`ref_sim`, `referencias_ruedas.m`): 1.0 m/s, 2.0 m/s, −0.8 m/s y parado; la
  rueda derecha frena con 1 m/s² de 6 a 7 s.
- **Ganancias:** `Gl`, `Gr` = `[kp ki kd imax omax]`, por defecto las de la CPU0
  (`ganancias_ugv.m`). Cámbialas en el workspace y vuelve a simular.

## PID de dirección (`ugv_pid_direccion.slx`)

```matlab
startup_grifo
crear_modelo_pid_direccion   % una vez
simular_pid_direccion        % 20 s: escalones a la derecha, vuelta a 0 y a la izquierda
```

Es la prueba `UGV_STEERING` de la pestaña Sintonización: los PID de las ruedas mantienen la
velocidad de avance (`v_avance`, 1 m/s por defecto) y el PID de dirección mueve el servo.
Scopes: **Direccion_medida** (consigna y medida), **Angulo_ruedas** (δ pedido y real),
**Servo** (µs), **Velocidad** y **Trayectoria**.

- `dir_var` (DIRVARIABLE): 0 rumbo (±90°), 1 guiñada (±30 °/s), 2 ángulo de ruedas (±15°).
  Cámbialo y vuelve a ejecutar `simular_pid_direccion` (crea la consigna adecuada).
- El rumbo de la simulación es el **real**, sin el estimador IMU + GPS: en el UGV la medida
  será el rumbo fusionado, con su ruido y sus correcciones.
- `P(8)` (BIAS) descentra el servo en la planta, pero no en el controlador: sirve para ver
  cuánto error deja un centro mal ajustado y si la integral lo corrige.

## Guiado: MANUAL, AUTO y RTL (`ugv_guiado.slx`)

```matlab
startup_grifo
crear_modelo_guiado                    % una vez
simular_guiado                         % AUTO, misión 'cuadrado'
escenario = 'rtl';    simular_guiado   % AUTO 15 s y vuelta a Home
escenario = 'manual'; simular_guiado   % la radio da la velocidad y la dirección
```

El guiado y el control son **dos subsistemas atómicos separados**, como `guia_tick()` y
`control()` en la CPU0: **Guiado** (modo, radio, misión en lat/lon, Home y WP0 → `ref`:
velocidades de rueda, δ_ref, ψ_ref, la sombra…) y **Control** (PID de las ruedas → PWM; δ_ref
directo al servo). **Modo** y **Radio** leen `modo_sim` y `rc_sim` (`escenario_guiado.m`).
**Sensores** simula lo que miden los sensores reales (`sensores_ugv.m`, errores en
`config_sensores.m`): GPS a 5 Hz con retardo y error lento + ruido, giróscopo con sesgo y ruido,
encoders cuantizados; `cfg_s(1) = 1` los deja perfectos. **Navegacion** (`navegacion_ugv.m`,
`config_navegacion.m`) estima posición, rumbo y velocidad con un **EKF** de 5 estados
(`ekf_navegacion.m`, por defecto); `cfg_n(1) = 1` lo hace como la CPU0 hoy (GPS directo + rumbo
complementario) y `cfg_n(1) = 0` usa la verdad. `cfg_s(13:14) = [20 30]` simula un corte de GPS. **Actuadores** es
`escribir_pwm()`. La planta arranca en WP0 (`origen`). En AUTO y RTL
la simulación se para sola al terminar. Scopes: **Velocidad**, **Rumbo**, **Angulo_ruedas**,
**Error_transversal**, **Error_navegacion** (posición y rumbo estimados contra la verdad) y
**Trayectoria** (en m desde WP0). `simular_guiado` dibuja además los
waypoints con su radio, Home, la sombra que persigue (migajas cada 0,5 s) y escribe el tiempo,
la distancia final y el error transversal.
