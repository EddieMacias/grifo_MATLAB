function m = metricas_escalon(t, y, t0, t1, r0, r1)
%METRICAS_ESCALON  Respuesta a un escalón de r0 a r1 que empieza en t0 (tramo t0..t1).
%   m = metricas_escalon(t, y, t0, t1, r0, r1)
%   m.subida         tiempo de subida 10-90 % (s)          (NaN si no llega)
%   m.sobreimpulso   % sobre el salto
%   m.establecimiento tiempo hasta quedar dentro del ±2 % del salto (s)
%   m.error_final    r1 − media del último 0.5 s del tramo
%   Mismas definiciones que la pestaña Sintonización y la pestaña Log de GRIFO.

k = t >= t0 & t < t1;
tt = t(k) - t0;  yy = y(k);  A = r1 - r0;
f = (yy - r0) / A;

i10 = find(f >= 0.1, 1);  i90 = find(f >= 0.9, 1);
if isempty(i10) || isempty(i90), m.subida = NaN; else, m.subida = tt(i90) - tt(i10); end
m.sobreimpulso = max(0, (max(f) - 1) * 100);
fuera = find(abs(yy - r1) > 0.02 * abs(A), 1, 'last');
if isempty(fuera), m.establecimiento = 0; else, m.establecimiento = tt(fuera); end
m.error_final = r1 - mean(yy(tt >= tt(end) - 0.5));
end
