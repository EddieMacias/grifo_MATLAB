% SIMULAR_GUIADO  El UGV recorre una misión en AUTO (ugv_guiado.slx) y se mide cómo la sigue.
%   >> startup_grifo
%   >> crear_modelo_guiado          % una vez
%   >> simular_guiado               % misión 'cuadrado'
%   Otras misiones u otra configuración:
%   >> mision = 'ocho';  simular_guiado          % 'cuadrado', 'zigzag' u 'ocho'
%   >> cfg(8) = 3;       simular_guiado          % LOOKAHEAD = 3 m
%   >> cfg(9) = 1.5;     simular_guiado          % VELCRUCERO = 1.5 m/s
%   >> cfg(11) = 1;      simular_guiado          % diferencial electrónico encendido
%   >> P(15) = 0.5;      simular_guiado          % más acople entre las ruedas (p.acople_traccion)

mdl = 'ugv_guiado';
if ~exist('P', 'var') || ~exist('p', 'var'), [P, p] = parametros_ugv(); end
if ~exist('Gl', 'var') || ~exist('Gr', 'var'), [Gl, Gr] = ganancias_ugv(); end
if ~exist('cfg', 'var'), cfg = config_guiado(); end
if ~exist('mision', 'var'), mision = 'cuadrado'; end
[WP, n_wp] = mision_ejemplo(mision);
x0 = zeros(6, 1);

load_system(mdl);
out = sim(mdl);
[t, M]  = serie_a_matriz(out.gnc_sim);    % [v_ref v psi_ref psi delta_ref delta xte dist wp completa]
[ts, Y] = serie_a_matriz(out.salida_sim);

completa = M(end, 10) >= 0.5;
radio_def = cfg(10);
rad = WP(1:n_wp, 3);  rad(rad <= 0) = radio_def;
d_fin = norm(Y(end, 5:6) - WP(n_wp, 1:2));

% Error transversal "en recta": lejos (> LOOKAHEAD + radio) de los dos extremos del tramo
k = M(:, 9);  recta = false(size(t));
for i = 1:numel(t)
    kk = min(max(round(k(i)), 2), n_wp);
    pos = interp1(ts, Y(:, 5:6), t(i));
    da = norm(pos - WP(kk - 1, 1:2));  db = norm(pos - WP(kk, 1:2));
    recta(i) = da > cfg(8) + rad(kk) && db > cfg(8) + rad(kk);
end
xte = M(:, 7);

fprintf('\nMisión ''%s'': %d waypoints · VELCRUCERO %.1f m/s · LOOKAHEAD %.1f m · diferencial %d\n', ...
    mision, n_wp - 1, cfg(9), cfg(8), cfg(11));
if completa
    fprintf('Completada en %.1f s · parada a %.2f m del último waypoint (radio %.1f m)\n', t(end), d_fin, rad(n_wp));
else
    fprintf('⚠ No se completó en %.0f s (va por el waypoint %d de %d)\n', t(end), k(end) - 1, n_wp - 1);
end
if any(recta)
    fprintf('Error transversal en recta: máx %.2f m · RMS %.2f m\n', max(abs(xte(recta))), sqrt(mean(xte(recta).^2)));
end
fprintf('Error transversal máximo (incluye las esquinas): %.2f m · RMS de todo el recorrido %.2f m\n', ...
    max(abs(xte)), sqrt(mean(xte.^2)));

figure('Name', 'Guiado', 'Color', 'w');
subplot(2, 2, [1 3]); hold on; grid on; axis equal;
plot(WP(1:n_wp, 2), WP(1:n_wp, 1), 'k--o', 'MarkerFaceColor', 'w');
a = linspace(0, 2 * pi, 60);
for i = 2:n_wp
    plot(WP(i, 2) + rad(i) * cos(a), WP(i, 1) + rad(i) * sin(a), ':', 'Color', [0.6 0.6 0.6]);
    text(WP(i, 2), WP(i, 1), sprintf('  WP%d', i - 1), 'FontSize', 8);
end
plot(Y(:, 6), Y(:, 5), 'LineWidth', 1.5);
xlabel('Este (m)'); ylabel('Norte (m)'); title(sprintf('Misión ''%s''', mision));
legend('misión', 'Location', 'best');
subplot(2, 2, 2); plot(t, M(:, 1), 'k--', t, M(:, 2)); grid on;
ylabel('m/s'); legend('v_{ref}', 'v'); title('Velocidad');
subplot(2, 2, 4); plot(t, xte); grid on;
ylabel('m'); xlabel('t (s)'); title('Error transversal (+ = derecha)');
