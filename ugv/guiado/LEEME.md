# ugv/guiado · Guiado del UGV (ICD 10.4)

| Archivo | Qué es |
|---|---|
| `guiado_ugv.m` | Un paso del guiado en AUTO: persecución pura sobre el tramo WP(k−1) → WP(k), llegada por radio o al pasar de largo, frenada en el último punto, rampa de velocidad y diferencial electrónico. Misma lógica que `GRIFO_Zynq/sdk/src/cpu0/guiado_cpu0.c` |
| `config_guiado.m` | `VELMAX`, `LOOKAHEAD`, `VELCRUCERO`, `RADIOWP`, `DIFERENCIAL`… con los valores de la CPU0 |
| `mision_ejemplo.m` | Misiones de prueba en metros: `cuadrado`, `zigzag` y `ocho` |

Trabaja en **metros locales** (norte, este) respecto de Home. En la CPU0, el envoltorio en C
convertirá la posición GPS (lat/lon) a metros antes de llamar al guiado generado.

Diferencias con la CPU0 que quedan fuera de esta simulación: MANUAL, RTL, HOLD por falta de GPS
y los eventos; el rumbo es el real (sin el estimador IMU + GPS).

Se simula con `ugv/simulink/crear_modelo_guiado.m` y `simular_guiado`. En el modelo, el
guiado y el control son **dos subsistemas atómicos separados** (`Guiado` → `ref` → `Control`),
como `guia_tick()` y `control()` en la CPU0, para generar el C de cada uno por separado. El
control está en `ugv/control/control_ugv.m` y los sensores en `ugv/modelos/sensores_ugv.m`.
