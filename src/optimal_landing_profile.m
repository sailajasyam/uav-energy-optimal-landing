function [t, z_ref, vz_ref, az_ref] = optimal_landing_profile(z0, vz0, T_land, dt)
% OPTIMAL_LANDING_PROFILE Minimum-acceleration/energy smooth landing curve.

    if nargin < 4, dt = 0.01; end
    t = 0:dt:T_land;

    % Solve 3rd-order boundary value problem: z(0)=z0, vz(0)=vz0, z(T)=0, vz(T)=0
    T = T_land;
    A = [1, 0, 0, 0;
         0, 1, 0, 0;
         1, T, T^2, T^3;
         0, 1, 2*T, 3*T^2];
    b = [z0; vz0; 0; 0];
    c = A \ b;

    z_ref  = c(1) + c(2)*t + c(3)*t.^2 + c(4)*t.^3;
    vz_ref = c(2) + 2*c(3)*t + 3*c(4)*t.^2;
    az_ref = 2*c(3) + 6*c(4)*t;
end
