%% Energy-Optimal Precision Landing with Ground-Effect Compensation
clear; clc; close all;

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'src'));

m = 1.2; g = 9.81; R_rotor = 0.12;
dt = 0.01; T_land = 5.0;
[t, z_ref, vz_ref, az_ref] = optimal_landing_profile(4.0, 0.0, T_land, dt);

N = numel(t);
z = 4.0; vz = 0.0;
z_hist = zeros(1, N);
T_hist = zeros(1, N);

for k = 1:N
    k_ige = ground_effect_model(z, R_rotor);
    az_cmd = az_ref(k) + 4.0*(z_ref(k) - z) + 3.2*(vz_ref(k) - vz);
    T_cmd  = m * (g + az_cmd) / k_ige; % Compensate ground-effect lift boost

    az_act = (T_cmd * k_ige) / m - g;
    vz = vz + dt * az_act;
    z  = max(0.0, z + dt * vz);

    z_hist(k) = z;
    T_hist(k) = T_cmd;
end

figure('Name', 'Energy-Optimal UAV Landing', 'Color', 'w');
subplot(2,1,1); hold on; grid on;
plot(t, z_ref, 'k--', 'LineWidth', 1.4, 'DisplayName', 'Optimal Ref');
plot(t, z_hist, 'b-', 'LineWidth', 1.6, 'DisplayName', 'Actual Altitude');
ylabel('Altitude z (m)'); title('Minimum-Energy Precision Landing'); legend('Location','best');

subplot(2,1,2); plot(t, T_hist, 'r-', 'LineWidth', 1.5); grid on;
xlabel('Time (s)'); ylabel('Commanded Thrust (N)');
title('Thrust Profile with Ground-Effect Compensation');
