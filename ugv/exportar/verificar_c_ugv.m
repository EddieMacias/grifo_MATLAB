function ok = verificar_c_ugv(tolerancia)
%VERIFICAR_C_UGV  Comprueba que el C generado (MEX gnc_ugv_mex) hace lo mismo que los .m.
%
%   ok = verificar_c_ugv          lo llama exportar_c_ugv antes de generar el C de la CPU0
%
%   Recorre los escenarios AUTO (cuadrado), RTL y MANUAL en lazo cerrado, con sensores
%   realistas. En cada paso de 10 ms llama a navegacion_ugv, guiado_ugv y control_ugv
%   en .m y en MEX con LAS MISMAS entradas y estados, y guarda la mayor diferencia de cada
%   salida. El lazo avanza con lo que da el .m.

if nargin < 1, tolerancia = 1e-9; end
if exist('gnc_ugv_mex', 'file') ~= 3
    error('No existe gnc_ugv_mex: ejecuta antes exportar_c_ugv');
end
[P, ~] = parametros_ugv();
[Gl, Gr] = ganancias_ugv();
cfg = config_guiado();
cfg_s = config_sensores();
cfg_n = config_navegacion();
dt = 0.01;
nombres = {'nav (Navegación)', 'estado de la navegación', 'ref (Guiado)', ...
           'estado del guiado', 'act (Control)', 'estado del control'};
peor = zeros(1, 6);
escenarios = {'auto', 'rtl', 'manual'};

for e = 1:numel(escenarios)
    [WP, n_wp, origen, home] = mision_ejemplo('cuadrado');
    [modo_sim, rc_sim, t_fin] = escenario_guiado(escenarios{e});
    x = zeros(6, 1);
    ss = sensores_estado0(cfg_s);  sn = navegacion_estado0();
    gs = [2; 0; 0; 0; -1; 0; 0; 0];  cs = [0; 0; 0; 1; 0; 0; 0; 1];
    N = round(t_fin / dt);
    for i = 1:N
        modo = modo_sim.Data(min(i, end));
        rc = rc_sim.Data(min(i, end), :)';
        [med, ss] = sensores_ugv(x, P, cfg_s, origen, ss, dt);

        [nav, sn1]  = navegacion_ugv(med, P, cfg_n, origen, sn, dt);
        [navc, snc] = gnc_ugv_mex('navegacion_ugv', med, P, cfg_n, origen, sn, dt);
        [ref, gs1]  = guiado_ugv(modo, nav, rc, WP, n_wp, home, origen, gs, cfg, dt);
        [refc, gsc] = gnc_ugv_mex('guiado_ugv', modo, nav, rc, WP, n_wp, home, origen, gs, cfg, dt);
        [act, cs1]  = control_ugv(ref, nav, cs, Gl, Gr, P, dt);
        [actc, csc] = gnc_ugv_mex('control_ugv', ref, nav, cs, Gl, Gr, P, dt);

        d = [dif(nav, navc), dif(sn1, snc), dif(ref, refc), dif(gs1, gsc), dif(act, actc), dif(cs1, csc)];
        peor = max(peor, d);
        sn = sn1;  gs = gs1;  cs = cs1;

        u = [act(1:2) * 10; act(3); 0; 0; 0];
        f = @(xx) modelo_rover(u, xx, P);
        k1 = f(x); k2 = f(x + dt / 2 * k1); k3 = f(x + dt / 2 * k2); k4 = f(x + dt * k3);
        x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
    end
    fprintf('     %-7s %6.1f s simulados\n', escenarios{e}, N * dt);
end

fprintf('     Mayor diferencia .m frente a C (MEX):\n');
for k = 1:6
    fprintf('       %-26s %.3g\n', nombres{k}, peor(k));
end
ok = all(peor <= tolerancia);
if ok
    fprintf('     CORRECTO: el C coincide con los .m (tolerancia %.0g)\n', tolerancia);
else
    fprintf(2, '     DIFERENCIAS por encima de %.0g: no exportes hasta revisarlas\n', tolerancia);
end
end

function d = dif(a, b)
% Diferencia máxima, en relativo para los valores grandes (lat/lon, µs del servo)
d = max(abs(a(:) - b(:)) ./ max(1, abs(a(:))));
end
