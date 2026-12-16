function lla = ne_a_lla(origen, n, e)
%NE_A_LLA  Inversa de lla_a_ne: punto a n metros al norte y e al este de origen.
%#codegen
%   lla = ne_a_lla(origen, n, e)    origen = [lat lon alt] (grados, m)  →  lla = [lat; lon; alt]
%   Lo usa la simulación para convertir la posición de la planta (metros) en lo que daría el GPS.
R = 6371000;
la = origen(1) * pi / 180;
lla = [origen(1) + n / R * 180 / pi; origen(2) + e / (R * cos(la)) * 180 / pi; origen(3)];
end
