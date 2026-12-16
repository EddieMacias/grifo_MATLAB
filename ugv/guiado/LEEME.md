# ugv/guiado · Guiado del UGV (ICD 10.4)

| Archivo | Qué es |
|---|---|
| `guiado_ugv.m` | Un paso (10 ms) del guiado en los cuatro modos: **MANUAL** (la radio da la velocidad y el ángulo de las ruedas), **HOLD** (parado), **AUTO** (persecución pura sobre la misión) y **RTL** (línea recta hasta Home). Rampa de velocidad y diferencial electrónico. Misma lógica que `guia_tick()` en `GRIFO_Zynq/sdk/src/cpu0/guiado_cpu0.c` |
| `config_guiado.m` | `VELMAX`, `LOOKAHEAD`, `LOOKAHEADT`, `VELCRUCERO`, `RADIOWP`, `DIFERENCIAL`… con los valores de la CPU0 |
| `mision_ejemplo.m` | Misiones de prueba en lat/lon alrededor de WP0: `cuadrado`, `zigzag` y `ocho`. Devuelve también `origen` (WP0) y `home` |
| `escenario_guiado.m` | Modo y radio a lo largo del tiempo: `auto`, `rtl` (AUTO 15 s y vuelta a Home) y `manual` |

## Coordenadas

Todo entra en **LLA** (lat, lon en grados), como en el UGV:

- **WP0 (`origen`)**: el origen de la **Tierra plana**. La misión, Home y la posición del GPS se
  pasan a metros respecto de WP0 (x = norte, y = este, `comun/lla_a_ne.m`) y la persecución pura
  trabaja en x, y. En la simulación, la planta arranca en WP0 y los sensores devuelven la
  posición otra vez en lat/lon (`comun/ne_a_lla.m`).
- **Home (`home`)**: el destino del RTL, independiente de WP0 (por defecto, el mismo punto).

## La sombra (punto que persigue)

La persecución pura persigue una **sombra** que se proyecta sobre la ruta a `Ld` metros por
delante del UGV: `Ld = max(LOOKAHEAD, |v| · LOOKAHEADT)`.

- `LOOKAHEAD` (`cfg(8)`, 2 m): distancia mínima.
- `LOOKAHEADT` (`cfg(13)`, Δt en s): con 0 la distancia es fija, como hoy en la CPU0; con Δt > 0
  la sombra se aleja al ir más rápido, lo que suaviza el guiado a alta velocidad.

El guiado devuelve la sombra (`ref(12:13)`, en m desde WP0) y `simular_guiado` la dibuja cada
0,5 s, como migajas sobre la ruta.

## Diferencias con la CPU0

- La CPU0 pasa cada tramo a metros respecto de su primer punto y toma Home del ítem 0 de la
  misión. Al exportar a C se cambiará a WP0 + Home separados, como aquí, y a `LOOKAHEADT`.
- Fuera de esta simulación: HOLD por falta de GPS y los eventos. La posición y el rumbo llegan
  de `ugv/modelos/navegacion_ugv.m`: EKF por defecto, o GPS directo + filtro complementario
  como la CPU0 hoy (`cfg_n(1) = 1`).

Se simula con `ugv/simulink/crear_modelo_guiado.m` y `simular_guiado`. En el modelo, el
guiado y el control son **dos subsistemas atómicos separados** (`Guiado` → `ref` → `Control`),
como `guia_tick()` y `control()` en la CPU0, para generar el C de cada uno por separado.
