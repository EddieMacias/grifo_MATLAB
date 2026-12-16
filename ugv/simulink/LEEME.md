# ugv/simulink · Planta en Simulink

Cómo montar `modelo_rover.m` en un modelo `.slx`:

1. Bloque **MATLAB Function** con este cuerpo:
   ```matlab
   function [destado, salida] = planta(u, estado, P)
   [destado, salida] = modelo_rover(u, estado, P);
   ```
   Entradas: `u` (6×1), `estado` (6×1), `P` (13×1, desde un bloque Constant con `parametros_ugv()`).
2. **Integrator** de 6 estados: `destado` → Integrator → `estado`, realimentado a la entrada `estado`.
   Condición inicial `[0; 0; 0; 0; 0; psi0]`.
3. **Solver:** paso fijo `ode4` a 1 ms para la planta. El control va a **100 Hz** (sample time 0,01),
   como el bucle de la CPU0, con un Zero-Order Hold en los PWM.
4. `salida(9:10)` (velocidad de las ruedas, rad/s) es lo que miden los encoders: es la
   realimentación de los PID de rueda.

Guarda aquí los `.slx` (por ejemplo `ugv_lazo_cerrado.slx`). Los temporales no se suben (`.gitignore`).
