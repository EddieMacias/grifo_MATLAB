# grifo_MATLAB

Modelos, simulaciones y diseño de control en MATLAB / Simulink para los vehículos de **GRIFO**
(Gestión Robótica Integrada de Flotas Operativas Robóticas).

| Repositorio | Qué tiene |
|---|---|
| [GCS_prototipo](https://github.com/EddieMacias/GCS_prototipo) | La estación de control GRIFO (Qt 6) y el ICD (`mavlink/ICD_GRIFO.md`) |
| [GRIFO_Zynq](https://github.com/EddieMacias/GRIFO_Zynq) | Firmware de la Zybo (AMP: CPU0 control, CPU1 comunicaciones) y la PL |
| **grifo_MATLAB** (este) | Plantas, controladores, generación de código C y análisis de logs |

## Estructura

```
grifo_MATLAB/
├── startup_grifo.m          añade las carpetas al path (ejecútalo al abrir MATLAB)
├── comun/
│   └── leer_log_gu.m        lee el log de la SD ($GUxxx, ICD 4.12) a tablas
├── ugv/
│   ├── modelos/
│   │   ├── modelo_rover.m   planta: 2 motores (MDD10A) + Ackermann (servo S3102)
│   │   └── parametros_ugv.m parámetros del UGV (los mismos nombres que GRIFO, ICD 7)
│   ├── scripts/             pruebas y medidas (prueba_modelo_rover.m)
│   ├── simulink/            modelos .slx de la planta en lazo cerrado
│   ├── control/             PID de velocidad y de dirección
│   ├── guiado/              guiado (MANUAL, HOLD, AUTO, RTL) y misiones de ejemplo
│   └── exportar/            exportar_c_ugv: Navegación + Guiado + Control → C para la CPU0
├── quad/                    cuadricóptero (futuro)
└── datos/ejemplos/          log_ugv_ejemplo.txt (log sintético en formato $GU)
```

## Empezar

1. Clona el repositorio (en Windows, en una ruta **sin espacios**, p. ej. `D:\proyectos\grifo_MATLAB`):
   ```
   git clone https://github.com/EddieMacias/grifo_MATLAB.git
   ```
2. Abre MATLAB en esa carpeta y ejecuta:
   ```matlab
   startup_grifo
   prueba_modelo_rover          % simula 12 s y dibuja velocidad, dirección, rumbo y trayectoria
   crear_modelo_ugv             % crea ugv_planta.slx (paso fijo ode4, 0.01 s = 100 Hz)
   simular_escalones            % la misma prueba en Simulink
   simular_desde_log            % reproduce un log del rover y compara modelo vs medido
   log = leer_log_gu('datos/ejemplos/log_ugv_ejemplo.txt');
   plot(log.CTL.t, log.CTL.v_ref, log.CTL.t, log.CTL.v); grid on; legend('v\_ref', 'v')
   ```

## Convenciones (las mismas que GRIFO y la Zynq)

- **Ejes:** x = norte, y = este, rumbo ψ en sentido horario desde el norte (NED).
- **Dirección:** δ > 0 = gira a la derecha; servo > 1500 µs = derecha (si sale al revés: `INVERTIRSERVO`).
- **Motores:** PWM con signo en milésimas (±1000), + = adelante, como la CPU0 lo escribe al MDD10A (PWM + DIR).
- **Tiempo del log:** `tick` a 100 Hz; `t = tick / 100` s.
- **Unidades del control** (`estado_ugv.h` de GRIFO_Zynq): referencias de rueda en rad/s, rumbo en °,
  salida de los PID de rueda en % con signo (−100..100), servo en µs.

## No se sube

Los temporales de Simulink (`slprj/`, `*.slxc`, `*_ert_rtw/`, `codegen/`) están en `.gitignore`.
El repositorio es **público**: no subas logs reales con datos sensibles.
