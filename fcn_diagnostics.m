function diagnostics = fcn_diagnostics(history, params)
%FCN_DIAGNOSTICS Compute and print simulation diagnostics.
%
% Inputs:
%   history - struct containing simulation histories
%   params  - struct containing simulation parameters
%
% Output:
%   diagnostics - struct containing useful scalar metrics

%% Unpack histories

time = history.time;

r = history.r;                  % actual position [x;y;z]
v = history.v;                  % actual velocity [vx;vy;vz]
eta = history.eta;              % actual attitude [phi;theta;psi]
omega = history.omega;          % actual body rates [p;q;r]

r_d = history.r_d;              % desired position
v_d = history.v_d;              % desired velocity
eta_d = history.eta_d;          % desired attitude

motor_cmd = history.motor_cmd;
motor_actual = history.motor_actual;

T_cmd = history.T_cmd;
T_actual = history.T_actual;

tau_cmd = history.tau_cmd;
tau_actual = history.tau_actual;

%% Error histories

pos_error_vec = r_d - r;
vel_error_vec = v_d - v;
att_error_vec = eta_d - eta;

pos_error_norm = vecnorm(pos_error_vec, 2, 1);
vel_error_norm = vecnorm(vel_error_vec, 2, 1);
att_error_norm = vecnorm(att_error_vec, 2, 1);

motor_error_vec = motor_cmd - motor_actual;
motor_error_norm = vecnorm(motor_error_vec, 2, 1);

tau_error_vec = tau_cmd - tau_actual;
tau_error_norm = vecnorm(tau_error_vec, 2, 1);

T_error = T_cmd - T_actual;

%% Max errors

diagnostics.max_pos_error = max(pos_error_norm);
diagnostics.max_x_error = max(abs(pos_error_vec(1,:)));
diagnostics.max_y_error = max(abs(pos_error_vec(2,:)));
diagnostics.max_z_error = max(abs(pos_error_vec(3,:)));

diagnostics.max_vel_error = max(vel_error_norm);

diagnostics.max_att_error = max(att_error_norm);
diagnostics.max_phi_error = max(abs(att_error_vec(1,:)));
diagnostics.max_theta_error = max(abs(att_error_vec(2,:)));
diagnostics.max_psi_error = max(abs(att_error_vec(3,:)));

diagnostics.max_motor_error = max(motor_error_norm);

diagnostics.max_T_error = max(abs(T_error));
diagnostics.max_tau_error = max(tau_error_norm);
diagnostics.max_tau_phi_error = max(abs(tau_error_vec(1,:)));
diagnostics.max_tau_theta_error = max(abs(tau_error_vec(2,:)));
diagnostics.max_tau_psi_error = max(abs(tau_error_vec(3,:)));

%% Final values

diagnostics.final_position = r(:,end);
diagnostics.final_velocity = v(:,end);
diagnostics.final_attitude = eta(:,end);
diagnostics.final_body_rates = omega(:,end);

diagnostics.final_position_error = r_d(:,end) - r(:,end);
diagnostics.final_velocity_error = v_d(:,end) - v(:,end);
diagnostics.final_attitude_error = eta_d(:,end) - eta(:,end);

%% Motor saturation checks

tol = 1e-9;

motor_lower_sat = motor_cmd <= tol;
motor_upper_sat = motor_cmd >= params.Tmax_motor - tol;

diagnostics.any_motor_saturated = any(motor_lower_sat(:)) || any(motor_upper_sat(:));

diagnostics.motor_lower_saturated = any(motor_lower_sat, 2);
diagnostics.motor_upper_saturated = any(motor_upper_sat, 2);

diagnostics.num_lower_saturation_samples = sum(motor_lower_sat, 2);
diagnostics.num_upper_saturation_samples = sum(motor_upper_sat, 2);

diagnostics.max_motor_cmd = max(motor_cmd, [], 2);
diagnostics.min_motor_cmd = min(motor_cmd, [], 2);

diagnostics.max_motor_actual = max(motor_actual, [], 2);
diagnostics.min_motor_actual = min(motor_actual, [], 2);

%% Attitude command limits

diagnostics.max_abs_phid = max(abs(eta_d(1,:)));
diagnostics.max_abs_thetad = max(abs(eta_d(2,:)));
diagnostics.max_abs_psid = max(abs(eta_d(3,:)));

diagnostics.phid_limit_hit = diagnostics.max_abs_phid >= params.anglemax - 1e-6;
diagnostics.thetad_limit_hit = diagnostics.max_abs_thetad >= params.anglemax - 1e-6;

%% Settling estimate

final_pos_error_norm = vecnorm(r_d(:,end) - r, 2, 1);

settling_threshold = 0.02; % meters
settled_indices = find(final_pos_error_norm < settling_threshold);

diagnostics.settling_threshold_m = settling_threshold;

if isempty(settled_indices)
    diagnostics.settling_time = NaN;
else
    % First time after which it stays within the threshold
    settling_time = NaN;

    for idx = settled_indices
        if all(final_pos_error_norm(idx:end) < settling_threshold)
            settling_time = time(idx);
            break
        end
    end

    diagnostics.settling_time = settling_time;
end

%% Print summary
att_est_error = history.eta - history.est_eta;

fprintf('Max phi estimate error   = %.6f rad\n', max(abs(att_est_error(1,:))))
fprintf('Max theta estimate error = %.6f rad\n', max(abs(att_est_error(2,:))))
fprintf('Max psi estimate error   = %.6f rad\n', max(abs(att_est_error(3,:))))
fprintf('Final phi estimate error   = %.6f rad\n', att_est_error(1,end))
fprintf('Final theta estimate error = %.6f rad\n', att_est_error(2,end))
fprintf('Final psi estimate error   = %.6f rad\n', att_est_error(3,end))

fprintf('\n================ SIMULATION DIAGNOSTICS ================\n')

fprintf('\n--- Position Tracking ---\n')
fprintf('Max 3D position error     = %.6f m\n', diagnostics.max_pos_error)
fprintf('Max x error               = %.6f m\n', diagnostics.max_x_error)
fprintf('Max y error               = %.6f m\n', diagnostics.max_y_error)
fprintf('Max z error               = %.6f m\n', diagnostics.max_z_error)

fprintf('\n--- Velocity Tracking ---\n')
fprintf('Max velocity error        = %.6f m/s\n', diagnostics.max_vel_error)

fprintf('\n--- Attitude Tracking ---\n')
fprintf('Max attitude error        = %.6f rad\n', diagnostics.max_att_error)
fprintf('Max phi error             = %.6f rad\n', diagnostics.max_phi_error)
fprintf('Max theta error           = %.6f rad\n', diagnostics.max_theta_error)
fprintf('Max psi error             = %.6f rad\n', diagnostics.max_psi_error)

fprintf('\n--- Force / Torque Tracking ---\n')
fprintf('Max total thrust error    = %.6f N\n', diagnostics.max_T_error)
fprintf('Max torque vector error   = %.8f N m\n', diagnostics.max_tau_error)
fprintf('Max tau_phi error         = %.8f N m\n', diagnostics.max_tau_phi_error)
fprintf('Max tau_theta error       = %.8f N m\n', diagnostics.max_tau_theta_error)
fprintf('Max tau_psi error         = %.8f N m\n', diagnostics.max_tau_psi_error)

fprintf('\n--- Motor Tracking / Saturation ---\n')
fprintf('Max motor tracking error  = %.6f N\n', diagnostics.max_motor_error)
fprintf('Any motor saturated?      = %d\n', diagnostics.any_motor_saturated)

vx_error = history.v(1,:) - history.est_v(1,:);
vy_error = history.v(2,:) - history.est_v(2,:);

fprintf('\n--- Optical Flow Velocity Estimation ---\n')
fprintf('Max vx estimate error  = %.6f m/s\n', max(abs(vx_error)))
fprintf('Max vy estimate error  = %.6f m/s\n', max(abs(vy_error)))
fprintf('RMS vx estimate error  = %.6f m/s\n', sqrt(mean(vx_error.^2)))
fprintf('RMS vy estimate error  = %.6f m/s\n', sqrt(mean(vy_error.^2)))

for i = 1:4
    fprintf('Motor %d cmd range         = [%.6f, %.6f] N\n', ...
        i, diagnostics.min_motor_cmd(i), diagnostics.max_motor_cmd(i))
    fprintf('Motor %d actual range      = [%.6f, %.6f] N\n', ...
        i, diagnostics.min_motor_actual(i), diagnostics.max_motor_actual(i))
    fprintf('Motor %d lower sat samples = %d\n', ...
        i, diagnostics.num_lower_saturation_samples(i))
    fprintf('Motor %d upper sat samples = %d\n', ...
        i, diagnostics.num_upper_saturation_samples(i))
end

fprintf('\n--- Attitude Command Limits ---\n')
fprintf('Max |phi_d|               = %.6f rad\n', diagnostics.max_abs_phid)
fprintf('Max |theta_d|             = %.6f rad\n', diagnostics.max_abs_thetad)
fprintf('Phi command limit hit?    = %d\n', diagnostics.phid_limit_hit)
fprintf('Theta command limit hit?  = %d\n', diagnostics.thetad_limit_hit)

fprintf('\n--- Final State ---\n')
fprintf('Final position            = [%.6f, %.6f, %.6f] m\n', ...
    diagnostics.final_position(1), diagnostics.final_position(2), diagnostics.final_position(3))
fprintf('Final velocity            = [%.6f, %.6f, %.6f] m/s\n', ...
    diagnostics.final_velocity(1), diagnostics.final_velocity(2), diagnostics.final_velocity(3))
fprintf('Final attitude            = [%.6f, %.6f, %.6f] rad\n', ...
    diagnostics.final_attitude(1), diagnostics.final_attitude(2), diagnostics.final_attitude(3))
fprintf('Final body rates          = [%.6f, %.6f, %.6f] rad/s\n', ...
    diagnostics.final_body_rates(1), diagnostics.final_body_rates(2), diagnostics.final_body_rates(3))

fprintf('\n--- Settling ---\n')
fprintf('Settling threshold        = %.4f m\n', diagnostics.settling_threshold_m)

if isnan(diagnostics.settling_time)
    fprintf('Settling time             = did not settle within threshold\n')
else
    fprintf('Settling time             = %.4f s\n', diagnostics.settling_time)
end

fprintf('\n========================================================\n')

end

