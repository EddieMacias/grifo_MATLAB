# ugv/exportar · Del modelo al C de la CPU0 (Zybo, SDK 2014.4)

Lo que corre dentro de los subsistemas **Navegacion**, **Guiado** y **Control** de
`ugv_guiado.slx` son tres funciones `.m` con `%#codegen`. Se exportan tal cual a C, así lo
validado en la simulación es exactamente lo que corre en la CPU0.

| Función | Bloque | En la CPU0 sustituye a |
|---|---|---|
| `navegacion_ugv` | EKF (5 estados) | `fusion_cpu0.c` |
| `guiado_ugv` | MANUAL / HOLD / AUTO / RTL, pure pursuit, diferencial | el cálculo de `guiado_cpu0.c` |
| `control_ugv` | PID de las ruedas y servo | `control()` de `main_cpu0.c` |

Los failsafes, la máquina de modos, la misión, el origen WP0 y los periféricos siguen en el C
escrito a mano de GRIFO_Zynq.

## Requisitos

```matlab
license('test', 'MATLAB_Coder')         % 1
license('test', 'RTW_Embedded_Coder')   % 1 (opcional: da un C más limpio)
```

Y un compilador de MEX: `mex -setup C` (en Windows, MinGW-w64 desde los Add-Ons de MATLAB).

## Exportar

```matlab
startup_grifo
exportar_c_ugv('C:\proyectos\GRIFO_Zynq')
```

1. **MEX y verificación** (`verificar_c_ugv`): recorre AUTO, RTL y MANUAL en lazo cerrado y
   compara en cada paso el `.m` con el C. Si algo difiere más de 1e-9, se detiene.
2. **C para ARM Cortex-A**: C89, sin `malloc`, sin `Inf`/`NaN`, un `.c` por cada `.m`.
   `dt = 0,01 s` queda fijo. Informe en `codegen/ugv_gnc/lib/html`.
3. **Copia** los `.c` y `.h` a `generado/ugv_gnc` y a `GRIFO_Zynq/sdk/src/cpu0/generado`.

Sin argumento solo deja la copia en `generado/ugv_gnc`.

## Firmas en C (lo que hay que llenar desde `g_ugv`)

El estado de cada bloque entra y sale por el mismo puntero, y la CPU0 lo guarda entre
llamadas. Las matrices van por columnas (`WP[60]`: primero las 20 latitudes, luego las
longitudes, luego los radios). La firma exacta la dan los `.h` generados.

| Función | Entradas | Estado | Salida |
|---|---|---|---|
| `navegacion_ugv` | `med[12]`, `P[16]`, `cfg_n[11]`, `origen[3]` | `s[42]` | `nav[8]` |
| `guiado_ugv` | `modo`, `nav[8]`, `rc[4]`, `WP[60]`, `n_wp`, `home[3]`, `origen[3]`, `cfg[13]` | `g[8]` | `ref[13]` |
| `control_ugv` | `ref[13]`, `nav[8]`, `Gl[5]`, `Gr[5]`, `P[16]` | `est[8]` | `act[3]` |

Estados iniciales: `s` = `navegacion_estado0()`, `g` = `[2 0 0 0 -1 0 0 0]`,
`est` = `[0 0 0 1 0 0 0 1]`.

## En el SDK 2014.4

1. Los archivos quedan en `sdk/src/cpu0/generado/`. En el proyecto de la CPU0:
   *C/C++ Build → Settings → ARM gcc compiler → Directories* añade `../src/generado`
   (o la ruta donde los importes), y en *Linker → Libraries* añade `m`.
2. Llama a `gnc_ugv_initialize()` una vez al arrancar y, cada 10 ms (FIT de 100 Hz),
   a las tres funciones en orden: navegación → guiado → control.
3. Mide el tiempo con `XTime_GetTime()` alrededor de las tres llamadas: debe quedar muy por
   debajo de 10 ms.

**No edites el C generado:** cambia el `.m`, valida en Simulink y vuelve a exportar.
