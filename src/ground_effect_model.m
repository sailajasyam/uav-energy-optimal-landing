function k_ige = ground_effect_model(z, rotor_radius)
% GROUND_EFFECT_MODEL Cheeseman-Bennett in-ground-effect thrust multiplier.

    if nargin < 2, rotor_radius = 0.12; end
    z_eff = max(z, 0.5 * rotor_radius);
    ratio = (rotor_radius / (4.0 * z_eff))^2;
    k_ige = 1.0 / max(1.0 - ratio, 0.5);
end
