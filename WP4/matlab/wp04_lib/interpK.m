function K = interpK(vG, Kg, v)
%INTERPK Gain at reference speed v [m/s]: linear interpolation in vG, clamped at the ends.
%   The e_y column is scaled by min(1, v/vG(1)): at standstill the robot cannot move sideways,
%   so lateral feedback would only make it spin on the spot.
vs = min(max(v, vG(1)), vG(end));
i = find(vG <= vs, 1, 'last');  i = min(i, numel(vG) - 1);
f = (vs - vG(i))/(vG(i+1) - vG(i));
K = (1 - f)*Kg(:,:,i) + f*Kg(:,:,i+1);
K(:,1) = K(:,1)*min(1, max(v, 0)/vG(1));
end
