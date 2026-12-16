function ne = lla_a_ne(a, b)
%LLA_A_NE  Posición de B respecto de A en metros locales [norte; este] (Tierra plana local).
%#codegen
%   ne = lla_a_ne(a, b)    a, b = [lat lon ...] en grados (lo que sobre se ignora)
%   Misma cuenta que ne() en GRIFO_Zynq/sdk/src/cpu0/guiado_cpu0.c: sobra para tramos de
%   cientos de metros. Con double, 1e-7° ≈ 1 cm (en la CPU0 la posición va en grados × 1e7).
R = 6371000;
la = a(1) * pi / 180;
ne = [(b(1) - a(1)) * pi / 180 * R; (b(2) - a(2)) * pi / 180 * R * cos(la)];
end
