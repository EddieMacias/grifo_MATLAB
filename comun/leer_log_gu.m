function log = leer_log_gu(archivo)
%LEER_LOG_GU  Lee un log de la SD del UGV GRIFO (tramas $GUxxx, ICD 4.12).
%   log = leer_log_gu('LOG_0003.TXT')
%
%   Cada línea es  $GUxxx,tick,campo1,campo2,...*hh  con checksum XOR al estilo NMEA.
%   Devuelve una estructura con una tabla por tipo de trama (log.CTL, log.RUE, log.IMU,
%   log.NAV, log.RCI, log.GPS, log.BAT, log.SYS, log.EVT, log.PAR, log.MIS, log.WPT,
%   log.CMD, log.REF, log.HDR). Todas tienen las columnas tick y t (s, tick / 100) y los
%   campos con los nombres del ICD. Los textos (nombre, texto, fw, vehiculo) son string y
%   los valores hex (sensores, crc) se convierten a número.
%   log.descartadas = número de líneas con checksum malo, cortadas o con campos de más/menos.
%
%   Ejemplo:
%     log = leer_log_gu('datos/ejemplos/log_ugv_ejemplo.txt');
%     plot(log.CTL.t, log.CTL.v_ref, log.CTL.t, log.CTL.v); legend('v\_ref', 'v')

def = containers.Map();
def('HDR') = {'fw', 'log_hz', 'vehiculo'};
def('PAR') = {'nombre', 'valor', 'resultado'};
def('MIS') = {'n_wp', 'crc', 'resultado'};
def('WPT') = {'seq', 'lat', 'lon', 'radio'};
def('CMD') = {'comando', 'p1', 'p2', 'resultado'};
def('REF') = {'test_id', 'seq', 'lazo', 'referencia', 'aux'};
def('EVT') = {'codigo', 'texto'};
def('CTL') = {'modo', 'fuente_ref', 'test_id', 'v_ref', 'v', 'psi_ref', 'psi', 'r_ref', 'r', ...
              'delta_ref', 'pwm_servo'};
def('RUE') = {'wr_ref', 'wr', 'wl_ref', 'wl', 'u_r', 'u_l', 'cnt_r', 'cnt_l'};
def('IMU') = {'yaw', 'pitch', 'roll', 'p', 'q', 'r', 'ax', 'ay', 'az'};
def('NAV') = {'wp', 'dist_wp', 'rumbo_wp', 'xte', 'psi_fus', 'sesgo_gyro', 'psi_valido'};
def('RCI') = {'ch1', 'ch3', 'ch5', 'ch6', 'modo_pedido', 'sentido', 'rc_perdida'};
def('GPS') = {'utc', 'lat', 'lon', 'alt', 'vel', 'cog', 'sats', 'fix', 'hacc'};
def('BAT') = {'mv', 'ma', 'mah', 'pct', 'celdas', 'estado'};
def('SYS') = {'sensores', 'armado', 'bloqueo', 'rx_ok', 'rx_perd', 'err_crc', 'desbordes'};
textos = {'fw', 'vehiculo', 'nombre', 'texto'};
hexas  = {'sensores', 'crc'};

lineas = regexp(fileread(archivo), '\r?\n', 'split');
n = numel(lineas);
etq = cell(n, 1);
par = cell(n, 1);
ok  = false(n, 1);
descartadas = 0;

for k = 1:n
    l = strtrim(lineas{k});
    if numel(l) < 10 || l(1) ~= '$'
        if ~isempty(l), descartadas = descartadas + 1; end
        continue
    end
    e = find(l == '*', 1, 'last');
    if isempty(e) || e + 2 > numel(l)
        descartadas = descartadas + 1;          % línea cortada (p. ej. corte de alimentación)
        continue
    end
    cs = uint8(0);
    cuerpo = uint8(l(2:e-1));
    for c = cuerpo
        cs = bitxor(cs, c);
    end
    if double(cs) ~= hex2dec(l(e+1:e+2))
        descartadas = descartadas + 1;
        continue
    end
    p = strsplit(l(2:e-1), ',');
    if numel(p) < 2 || numel(p{1}) ~= 5 || ~strncmp(p{1}, 'GU', 2)
        descartadas = descartadas + 1;
        continue
    end
    etq{k} = p{1}(3:5);
    par{k} = p(2:end);
    ok(k) = true;
end

etq = etq(ok);
par = par(ok);
log = struct();
for et = unique(etq)'
    nombre = et{1};
    filas = par(strcmp(etq, nombre));
    if isKey(def, nombre)
        campos = def(nombre);
    else                                         % trama nueva: columnas c1, c2, ...
        m = max(cellfun(@numel, filas)) - 1;
        campos = arrayfun(@(j) sprintf('c%d', j), 1:m, 'UniformOutput', false);
    end
    bien = cellfun(@numel, filas) == numel(campos) + 1;
    descartadas = descartadas + sum(~bien);
    filas = filas(bien);
    if isempty(filas), continue; end
    M = vertcat(filas{:});
    tick = str2double(M(:, 1));
    T = table(tick, tick / 100, 'VariableNames', {'tick', 't'});
    for j = 1:numel(campos)
        col = M(:, j + 1);
        c = campos{j};
        if any(strcmp(c, textos))
            T.(c) = string(col);
        elseif any(strcmp(c, hexas))
            T.(c) = hex2dec(regexprep(col, '^0[xX]', ''));
        else
            T.(c) = str2double(col);
        end
    end
    log.(nombre) = T;
end
log.descartadas = descartadas;
end
