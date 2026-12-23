function U = lqrLaw(P, vG, Kg, ref, e)
%LQRLAW Controller C1 before protection: U = U_ff(ref) - K(v_r) e.
%   ref = [v_r a_r Om_r al_r] (m/s, m/s^2, rad/s, rad/s^2), e = [e_y e_psi e_v e_Om].
%   U = [V_R; V_L] [V].
U = feedforward(P, ref(1), ref(2), ref(3), ref(4)) - interpK(vG, Kg, ref(1))*e(:);
end
