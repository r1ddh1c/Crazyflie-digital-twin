function fcn_plots(history, params)
%FCN_PLOTS Generate selected Crazyflie simulation plots.
%
% Toggle plot groups below as needed.

time = history.time;

r = history.r;
v = history.v;
eta = history.eta;

r_d = history.r_d;
eta_d = history.eta_d;

%% Plot options

plot_tracking        = false;   % true state vs desired
plot_est_attitude    = false;  % attitude true vs estimated
plot_est_altitude    = false;   % altitude and vertical velocity estimates
plot_est_flow        = true;   % optical-flow velocity estimates
plot_est_position    = true;   % estimated x,y,z position
plot_motors          = false;  % motor command/actual
plot_torques         = false;  % commanded/actual torques
plot_paths           = true;   % XY and 3D paths

%% ============================================================
% 1. Tracking: actual state vs desired state
% ============================================================

if plot_tracking

    figure
    subplot(3,1,1)
    plot(time, r_d(1,:), '--', 'LineWidth', 2)
    hold on
    plot(time, r(1,:), 'LineWidth', 2)
    ylabel('x (m)')
    legend('x_d','x','Location','best')
    title('Position Tracking')
    grid on

    subplot(3,1,2)
    plot(time, r_d(2,:), '--', 'LineWidth', 2)
    hold on
    plot(time, r(2,:), 'LineWidth', 2)
    ylabel('y (m)')
    legend('y_d','y','Location','best')
    grid on

    subplot(3,1,3)
    plot(time, r_d(3,:), '--', 'LineWidth', 2)
    hold on
    plot(time, r(3,:), 'LineWidth', 2)
    xlabel('Time (s)')
    ylabel('z (m)')
    legend('z_d','z','Location','best')
    grid on

    figure
    plot(time, r_d(1,:) - r(1,:), 'LineWidth', 2)
    hold on
    plot(time, r_d(2,:) - r(2,:), 'LineWidth', 2)
    plot(time, r_d(3,:) - r(3,:), 'LineWidth', 2)
    xlabel('Time (s)')
    ylabel('Tracking Error (m)')
    legend('x_d - x','y_d - y','z_d - z','Location','best')
    title('Position Tracking Errors')
    grid on

    figure
    subplot(3,1,1)
    plot(time, eta_d(1,:), '--', 'LineWidth', 2)
    hold on
    plot(time, eta(1,:), 'LineWidth', 2)
    ylabel('\phi (rad)')
    legend('\phi_d','\phi','Location','best')
    title('Attitude Tracking')
    grid on

    subplot(3,1,2)
    plot(time, eta_d(2,:), '--', 'LineWidth', 2)
    hold on
    plot(time, eta(2,:), 'LineWidth', 2)
    ylabel('\theta (rad)')
    legend('\theta_d','\theta','Location','best')
    grid on

    subplot(3,1,3)
    plot(time, eta_d(3,:), '--', 'LineWidth', 2)
    hold on
    plot(time, eta(3,:), 'LineWidth', 2)
    xlabel('Time (s)')
    ylabel('\psi (rad)')
    legend('\psi_d','\psi','Location','best')
    grid on

end

%% ============================================================
% 2. Attitude estimation
% ============================================================

if plot_est_attitude && isfield(history, 'est_eta')

    figure

    subplot(3,1,1)
    plot(time, history.eta(1,:), 'LineWidth', 2)
    hold on
    plot(time, history.est_eta(1,:), '--', 'LineWidth', 2)
    ylabel('\phi (rad)')
    legend('true','estimated','Location','best')
    title('Attitude Estimate')
    grid on

    subplot(3,1,2)
    plot(time, history.eta(2,:), 'LineWidth', 2)
    hold on
    plot(time, history.est_eta(2,:), '--', 'LineWidth', 2)
    ylabel('\theta (rad)')
    legend('true','estimated','Location','best')
    grid on

    subplot(3,1,3)
    plot(time, history.eta(3,:), 'LineWidth', 2)
    hold on
    plot(time, history.est_eta(3,:), '--', 'LineWidth', 2)
    xlabel('Time (s)')
    ylabel('\psi (rad)')
    legend('true','estimated','Location','best')
    grid on

    figure
    plot(time, history.eta(1,:) - history.est_eta(1,:), 'LineWidth', 2)
    hold on
    plot(time, history.eta(2,:) - history.est_eta(2,:), 'LineWidth', 2)
    plot(time, history.eta(3,:) - history.est_eta(3,:), 'LineWidth', 2)
    xlabel('Time (s)')
    ylabel('Attitude Error (rad)')
    legend('\phi - \hat{\phi}','\theta - \hat{\theta}','\psi - \hat{\psi}','Location','best')
    title('Attitude Estimation Error')
    grid on

end

%% ============================================================
% 3. Altitude and vertical velocity estimation
% ============================================================

if plot_est_altitude && isfield(history, 'est_r')

    figure

    subplot(2,1,1)
    plot(time, history.r(3,:), 'LineWidth', 2)
    hold on
    plot(time, history.est_r(3,:), '--', 'LineWidth', 2)
    plot(time, history.r_d(3,:), ':', 'LineWidth', 2)
    ylabel('z (m)')
    legend('true z','estimated z','desired z','Location','best')
    title('Altitude Estimate')
    grid on

    subplot(2,1,2)
    plot(time, history.r(3,:) - history.est_r(3,:), 'LineWidth', 2)
    xlabel('Time (s)')
    ylabel('z - \hat{z} (m)')
    title('Altitude Estimation Error')
    grid on

    figure

    subplot(2,1,1)
    plot(time, history.v(3,:), 'LineWidth', 2)
    hold on
    plot(time, history.est_v(3,:), '--', 'LineWidth', 2)
    ylabel('v_z (m/s)')
    legend('true v_z','estimated v_z','Location','best')
    title('Vertical Velocity Estimate')
    grid on

    subplot(2,1,2)
    plot(time, history.v(3,:) - history.est_v(3,:), 'LineWidth', 2)
    xlabel('Time (s)')
    ylabel('v_z - \hat{v}_z (m/s)')
    title('Vertical Velocity Estimation Error')
    grid on

    if isfield(history, 'z_range')
        figure
        plot(time, history.z_range, 'LineWidth', 2)
        hold on
        plot(time, history.r(3,:), '--', 'LineWidth', 2)
        xlabel('Time (s)')
        ylabel('Range / altitude (m)')
        legend('range measurement','true vertical z','Location','best')
        title('Range Sensor Measurement')
        grid on
    end

end

%% ============================================================
% 4. Optical-flow horizontal velocity estimation
% ============================================================

if plot_est_flow && isfield(history, 'flow')

    figure

    subplot(2,1,1)
    plot(time, history.v(1,:), 'LineWidth', 2)
    hold on
    plot(time, history.est_v(1,:), '--', 'LineWidth', 2)
    ylabel('v_x (m/s)')
    legend('true v_x','estimated v_x','Location','best')
    title('Horizontal Velocity Estimate from Optical Flow')
    grid on

    subplot(2,1,2)
    plot(time, history.v(2,:), 'LineWidth', 2)
    hold on
    plot(time, history.est_v(2,:), '--', 'LineWidth', 2)
    xlabel('Time (s)')
    ylabel('v_y (m/s)')
    legend('true v_y','estimated v_y','Location','best')
    grid on

    figure
    plot(time, history.v(1,:) - history.est_v(1,:), 'LineWidth', 2)
    hold on
    plot(time, history.v(2,:) - history.est_v(2,:), 'LineWidth', 2)
    xlabel('Time (s)')
    ylabel('Velocity Error (m/s)')
    legend('v_x - \hat{v}_x','v_y - \hat{v}_y','Location','best')
    title('Horizontal Velocity Estimation Error')
    grid on

    figure

    subplot(2,1,1)
    plot(time, history.flow(1,:), 'LineWidth', 2)
    ylabel('flow_x (1/s)')
    title('Optical Flow Measurements')
    grid on

    subplot(2,1,2)
    plot(time, history.flow(2,:), 'LineWidth', 2)
    xlabel('Time (s)')
    ylabel('flow_y (1/s)')
    grid on

end

%% ============================================================
% 5. Horizontal position estimate
% ============================================================

if plot_est_position && isfield(history, 'est_r')

    figure

    subplot(2,1,1)
    plot(time, history.r(1,:), 'LineWidth', 2)
    hold on
    plot(time, history.est_r(1,:), '--', 'LineWidth', 2)
    plot(time, history.r_d(1,:), ':', 'LineWidth', 2)
    ylabel('x (m)')
    legend('true x','estimated x','desired x','Location','best')
    title('Horizontal Position Estimate')
    grid on

    subplot(2,1,2)
    plot(time, history.r(2,:), 'LineWidth', 2)
    hold on
    plot(time, history.est_r(2,:), '--', 'LineWidth', 2)
    plot(time, history.r_d(2,:), ':', 'LineWidth', 2)
    xlabel('Time (s)')
    ylabel('y (m)')
    legend('true y','estimated y','desired y','Location','best')
    grid on

    figure
    plot(time, history.r(1,:) - history.est_r(1,:), 'LineWidth', 2)
    hold on
    plot(time, history.r(2,:) - history.est_r(2,:), 'LineWidth', 2)
    xlabel('Time (s)')
    ylabel('Position Error (m)')
    legend('x - \hat{x}','y - \hat{y}','Location','best')
    title('Horizontal Position Estimation Error')
    grid on

end

%% ============================================================
% 6. Path plots
% ============================================================

if plot_paths

    figure
    plot(history.r(1,:), history.r(2,:), 'LineWidth', 2)
    hold on
    if isfield(history, 'est_r')
        plot(history.est_r(1,:), history.est_r(2,:), '--', 'LineWidth', 2)
    end
    plot(history.r_d(1,:), history.r_d(2,:), ':', 'LineWidth', 2)
    xlabel('x (m)')
    ylabel('y (m)')
    legend('true path','estimated path','desired path','Location','best')
    title('XY Path')
    grid on
    axis equal

    figure
    plot3(history.r(1,:), history.r(2,:), history.r(3,:), 'LineWidth', 2)
    hold on
    if isfield(history, 'est_r')
        plot3(history.est_r(1,:), history.est_r(2,:), history.est_r(3,:), '--', 'LineWidth', 2)
    end
    plot3(history.r_d(1,:), history.r_d(2,:), history.r_d(3,:), ':', 'LineWidth', 2)
    xlabel('x (m)')
    ylabel('y (m)')
    zlabel('z (m)')
    legend('true path','estimated path','desired path','Location','best')
    title('3D Flight Path')
    grid on
    axis equal

end

%% ============================================================
% 7. Motors
% ============================================================

if plot_motors && isfield(history, 'motor_cmd') && isfield(history, 'motor_actual')

    figure
    for i = 1:4
        subplot(4,1,i)
        plot(time, history.motor_cmd(i,:), '--', 'LineWidth', 2)
        hold on
        plot(time, history.motor_actual(i,:), 'LineWidth', 2)
        ylabel(sprintf('T_%d (N)', i))
        legend('commanded','actual','Location','best')
        grid on
    end
    xlabel('Time (s)')
    sgtitle('Motor Command vs Actual Thrust')

end

%% ============================================================
% 8. Torques
% ============================================================

if plot_torques && isfield(history, 'tau_cmd') && isfield(history, 'tau_actual')

    figure

    subplot(3,1,1)
    plot(time, history.tau_cmd(1,:), '--', 'LineWidth', 2)
    hold on
    plot(time, history.tau_actual(1,:), 'LineWidth', 2)
    ylabel('\tau_\phi (N m)')
    legend('commanded','actual','Location','best')
    title('Torque Tracking')
    grid on

    subplot(3,1,2)
    plot(time, history.tau_cmd(2,:), '--', 'LineWidth', 2)
    hold on
    plot(time, history.tau_actual(2,:), 'LineWidth', 2)
    ylabel('\tau_\theta (N m)')
    legend('commanded','actual','Location','best')
    grid on

    subplot(3,1,3)
    plot(time, history.tau_cmd(3,:), '--', 'LineWidth', 2)
    hold on
    plot(time, history.tau_actual(3,:), 'LineWidth', 2)
    xlabel('Time (s)')
    ylabel('\tau_\psi (N m)')
    legend('commanded','actual','Location','best')
    grid on

end

%% kalman comparision 

figure
subplot(3, 1, 1)
plot(time, history.v(3,:), 'LineWidth', 2)
hold on
plot(time, history.vz_raw, '--', 'LineWidth', 1)
plot(time, history.est_v(3,:), 'LineWidth', 2)
xlabel('Time (s)')
ylabel('v_z (m/s)')
legend('true v_z','raw differentiated v_z','Kalman v_z')
title('Vertical Velocity: Raw Differentiation vs Kalman Filter')
grid on

subplot(3, 1, 2)
plot(time, history.v(1,:), 'LineWidth', 2)
hold on

plot(time, history.est_v(1,:), 'LineWidth', 2)
plot(time, history.vx_raw, '--', 'LineWidth', 1)
xlabel('Time (s)')
ylabel('v_z (m/s)')
legend('true v_x','raw differentiated v_x','Kalman v_x')
title('Planar X Velocity: Raw Differentiation vs Kalman Filter')
grid on

subplot(3, 1, 3)
plot(time, history.v(2,:), 'LineWidth', 2)
hold on

plot(time, history.est_v(2,:), 'LineWidth', 2)
plot(time, history.vy_raw, '--', 'LineWidth', 1)
xlabel('Time (s)')
ylabel('v_y (m/s)')
legend('true v_y','raw differentiated v_y','Kalman v_y')
title('Planar Y Velocity: Raw Differentiation vs Kalman Filter')
grid on


end