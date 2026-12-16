% SIMULAR_GUIADO  Simula ugv_guiado.slx en un escenario (AUTO, RTL o MANUAL) y mide el resultado.
%   >> startup_grifo
%   >> crear_modelo_guiado                       % una vez
%   >> simular_guiado                            % AUTO, misión 'cuadrado'
%   Escenarios y misiones:
%   >> escenario = 'rtl';     simular_guiado     % AUTO 15 s y después vuelta a Home
%   >> escenario = 'manual';  simular_guiado     % con la radio: recto, giros y marcha atrás
%   >> mision = 'ocho';       simular_guiado     % 'cuadrado', 'zigzag' u 'ocho'
%   Coordenadas:
%   >> origen = [4.60 -74.08 2600];  simular_guiado   % otro WP0 [lat lon alt] (la misión se
%                                                     % construye alrededor de él)
%   >> home_ne = [-5 3];             simular_guiado   % Home a 5 m al sur y 3 m al este de WP0
%   Configuración:
%   >> cfg(8) = 3;    simular_guiado             % LOOKAHEAD = 3 m
%   >> cfg(13) = 2;   simular_guiado             % Δt de la sombra: va a max(LOOKAHEAD, v·2 s)
%   >> cfg(9) = 1.5;  simular_guiado             % VELCRUCERO = 1.5 m/s
%   >> cfg(11) = 1;   simular_guiado             % diferencial electrónico encendido
%   >> P(15) = 0.5;   simular_guiado             % más acople entre las ruedas
%   Sensores y navegación:
%   >> cfg_s(1) = 1;  simular_guiado             % sensores perfectos (como antes)
%   >> cfg_s(5) = 2;  simular_guiado             % GPS peor: 2 m de error lento
%   >> cfg_n(1) = 1;  simular_guiado             % navegación como la CPU0 hoy (sin EKF)
%   >> cfg_n(1) = 0;  simular_guiado             % el guiado usa la verdad (sin estimador)
%   >> cfg_s(13:14) = [20 30]; simular_guiado    % corte de GPS de 20 a 30 s
%   Para volver a los valores por defecto: startup_grifo (o clear escenario mision home_ne)

mdl = 'ugv_guiado';
if ~exist('P', 'var') || ~exist('p', 'var'), [P, p] = parametros_ugv(); end
if ~exist('Gl', 'var') || ~exist('Gr', 'var'), [Gl, Gr] = ganancias_ugv(); end
if ~exist('cfg', 'var') || numel(cfg) < 13, cfg = config_guiado(); end
if ~exist('cfg_s', 'var'), cfg_s = config_sensores(); end
if ~exist('cfg_n', 'var'), cfg_n = config_navegacion(); end
if ~exist('mision', 'var'), mision = 'cuadrado'; end
if ~exist('escenario', 'var'), escenario = 'auto'; end
if ~exist('origen', 'var'), origen = []; end
[WP, n_wp, origen, home] = mision_ejemplo(mision, origen);
if exist('home_ne', 'var') && numel(home_ne) >= 2
    h = ne_a_lla(origen, home_ne(1), home_ne(2));
    home = [h(1:2)' 0];
end
[modo_sim, rc_sim, t_fin] = escenario_guiado(escenario);
x0 = zeros(6, 1);

load_system(mdl);
out = sim(mdl, 'StopTime', num2str(t_fin));
[t, M]  = serie_a_matriz(out.gnc_sim);   % [v_ref v psi_ref psi delta_ref delta xte dist wp completa modo sombra_x sombra_y
                                         %  psi_real err_pos_nav err_rumbo_nav]
[ts, Y] = serie_a_matriz(out.salida_sim);

% Misión y Home en metros respecto de WP0, para medir y dibujar
W = zeros(n_wp, 2);
for i = 1:n_wp, W(i, :) = lla_a_ne(origen, WP(i, :))'; end
H = lla_a_ne(origen, home)';
rad = WP(1:n_wp, 3);  rad(rad <= 0) = cfg(10);
rad_h = home(3);  if rad_h <= 0, rad_h = cfg(10); end
modo = M(:, 11);  termino = M(end, 10) >= 0.5;
% Error transversal REAL (posición verdadera de la planta respecto del tramo que sigue el guiado)
xte = zeros(size(t));
P_real = interp1(ts, Y(:, 5:6), t);
for i = 1:numel(t)
    if modo(i) == 3 && exist('i_rtl0', 'var') && ~isempty(i_rtl0)
        A = P_rtl0;  B = H;
    else
        kk = min(max(round(M(i, 9)), 2), n_wp);  A = W(kk - 1, :);  B = W(kk, :);
    end
    if modo(i) == 3 && (~exist('i_rtl0', 'var') || isempty(i_rtl0))
        i_rtl0 = i;  P_rtl0 = P_real(i, :);  A = P_rtl0;  B = H;
    end
    d = B - A;  q = P_real(i, :) - A;
    if norm(d) > 0.01, xte(i) = -(q(1) * d(2) - q(2) * d(1)) / norm(d); end
end
clear i_rtl0 P_rtl0

fprintf('\nEscenario ''%s'' · misión ''%s'' · WP0 = %.6f, %.6f · VELCRUCERO %.1f m/s · LOOKAHEAD %.1f m · Δt %.1f s · diferencial %d\n', ...
    escenario, mision, origen(1), origen(2), cfg(9), cfg(8), cfg(13), cfg(11));
nombres_nav = {'la verdad', 'GPS directo + rumbo complementario (CPU0)', 'EKF'};
if cfg_s(1) >= 0.5
    txt_s = 'perfectos';
else
    txt_s = sprintf('realistas (GPS %g Hz, %.1f m, retardo %.2f s; giróscopo %.1f °/s de sesgo)', ...
        cfg_s(3), cfg_s(5), cfg_s(4), cfg_s(10));
end
fprintf('Sensores %s · navegación: %s\n', txt_s, nombres_nav{min(max(round(cfg_n(1)), 0), 2) + 1});
fprintf('Error de la navegación: posición RMS %.2f m (máx %.2f) · rumbo RMS %.1f° (máx %.1f)\n', ...
    sqrt(mean(M(:, 15).^2)), max(M(:, 15)), sqrt(mean(M(:, 16).^2)), max(abs(M(:, 16))));
switch lower(escenario)
    case 'auto'
        k = M(:, 9);  recta = false(size(t));
        for i = 1:numel(t)
            kk = min(max(round(k(i)), 2), n_wp);
            pos = interp1(ts, Y(:, 5:6), t(i));
            recta(i) = norm(pos - W(kk - 1, :)) > cfg(8) + rad(kk) && norm(pos - W(kk, :)) > cfg(8) + rad(kk);
        end
        if termino
            fprintf('Completada en %.1f s · parada a %.2f m del último waypoint (radio %.1f m)\n', ...
                t(end), norm(Y(end, 5:6) - W(n_wp, :)), rad(n_wp));
        else
            fprintf('⚠ No se completó en %.0f s (va por el waypoint %d de %d)\n', t(end), k(end) - 1, n_wp - 1);
        end
        if any(recta)
            fprintf('Error transversal real en recta: máx %.2f m · RMS %.2f m\n', max(abs(xte(recta))), sqrt(mean(xte(recta).^2)));
        end
        fprintf('Error transversal real máximo (incluye las esquinas): %.2f m · RMS de todo el recorrido %.2f m\n', ...
            max(abs(xte)), sqrt(mean(xte.^2)));
    case 'rtl'
        i_rtl = find(modo == 3, 1);
        if ~isempty(i_rtl)
            p_rtl = interp1(ts, Y(:, 5:6), t(i_rtl));
            fprintf('RTL a los %.1f s, a %.1f m de Home · ', t(i_rtl), norm(p_rtl - H));
        end
        if termino
            fprintf('llegó a Home a los %.1f s · parado a %.2f m (radio %.1f m)\n', t(end), norm(Y(end, 5:6) - H), rad_h);
        else
            fprintf('⚠ no llegó a Home en %.0f s (a %.1f m)\n', t(end), norm(Y(end, 5:6) - H));
        end
    case 'manual'
        fprintf('MANUAL: velocidad máx %.2f m/s adelante y %.2f m/s atrás · posición final %.1f m norte, %.1f m este\n', ...
            max(M(:, 2)), min(M(:, 2)), Y(end, 5), Y(end, 6));
end

figure('Name', 'Guiado', 'Color', 'w');
subplot(2, 2, [1 3]); hold on; grid on; axis equal;
a = linspace(0, 2 * pi, 60);
if ~strcmpi(escenario, 'manual')
    plot(W(:, 2), W(:, 1), 'k--o', 'MarkerFaceColor', 'w');
    for i = 2:n_wp
        plot(W(i, 2) + rad(i) * cos(a), W(i, 1) + rad(i) * sin(a), ':', 'Color', [0.6 0.6 0.6]);
        text(W(i, 2), W(i, 1), sprintf('  WP%d', i - 1), 'FontSize', 8);
    end
end
plot(H(2), H(1), 'ks', 'MarkerSize', 9, 'MarkerFaceColor', [1 0.8 0.2]);
text(H(2), H(1), '  Home', 'FontSize', 8);
plot(0, 0, 'k^', 'MarkerFaceColor', 'k');  text(0, 0, '  WP0', 'FontSize', 8);
plot(Y(:, 6), Y(:, 5), 'LineWidth', 1.5);
if ~strcmpi(escenario, 'manual')               % la sombra, cada 0,5 s (las "migajas")
    j = 1:50:numel(t);
    plot(M(j, 13), M(j, 12), '.', 'Color', [0.85 0.33 0.1], 'MarkerSize', 8);
end
xlabel('Este (m, desde WP0)'); ylabel('Norte (m, desde WP0)');
title(sprintf('''%s'' · misión ''%s''', escenario, mision));
subplot(2, 2, 2); plot(t, M(:, 1), 'k--', t, M(:, 2)); grid on;
ylabel('m/s'); legend('v_{ref}', 'v'); title('Velocidad');
subplot(2, 2, 4);
if strcmpi(escenario, 'manual')
    plot(t, M(:, 5), 'k--', t, M(:, 6)); grid on;
    ylabel('°'); xlabel('t (s)'); legend('\delta_{ref} (radio)', '\delta'); title('Ángulo de las ruedas');
else
    plot(t, xte); grid on;
    ylabel('m'); xlabel('t (s)'); title('Error transversal real (+ = derecha)');
end

figure('Name', 'Navegación', 'Color', 'w');
subplot(2, 1, 1); plot(t, M(:, 15)); grid on;
ylabel('m'); title('Error de la posición estimada');
subplot(2, 1, 2); plot(t, M(:, 16)); grid on;
ylabel('°'); xlabel('t (s)'); title('Error del rumbo estimado');

