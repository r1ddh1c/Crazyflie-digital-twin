clear; clc; close all;

%% Phase 5.3A: Attitude Estimator Validation
% Goal:
% Known true attitude -> simulated IMU -> complementary filter -> compare estimate vs truth

%% Parameters

g = 9.81;

dt = 0.005;
tfinal = 20;
time = 0:dt:tfinal;
N = length(time);

alpha = 0.95;     % complementary filter gyro weight

test_case = "combined";   
% Options:
% "roll"
% "pitch"
% "combined"

%% Estimator initial state

eta_hat = [0; 0; 0];      % [phi_hat; theta_hat; psi_hat]

%% Histories

eta_true_hist = zeros(3,N);      % true [phi; theta; psi]
omega_true_hist = zeros(3,N);    % true [p; q; r]

gyro_hist = zeros(3,N);
accel_hist = zeros(3,N);

eta_acc_hist = zeros(3,N);       % accel-based [phi_acc; theta_acc; NaN]
eta_hat_hist = zeros(3,N);       % estimated [phi_hat; theta_hat; psi_hat]

%% Main estimator loop

for k = 1:N

    t = time(k);

    % 1. Generate known true attitude and body rates
    [eta_true, omega_true] = fcn_attitude_truth(t, test_case);

    phi = eta_true(1);
    theta = eta_true(2);
    psi = eta_true(3);

    % 2. Simulate ideal IMU measurements
    sensors = fcn_sensor_attitude(eta_true, omega_true, g);
    bg = [0.01; -0.005; 0.008];
    gyro_meas = sensors.gyro + bg;
    sigma_accel = 0.10;   % m/s^2
    accel_meas = sensors.accel + sigma_accel*randn(3,1) + [0.5; 0; 0] ;

    % 3. Run complementary-filter attitude estimator
    eta_hat = fcn_estimator_attitude_complementary(eta_hat, gyro_meas, accel_meas, alpha, dt);

    % 4. Compute accelerometer-only roll/pitch for plotting
    fx = accel_meas(1);
    fy = accel_meas(2);
    fz = accel_meas(3);

    phi_acc = atan2(fy, fz);
    theta_acc = atan2(-fx, sqrt(fy^2 + fz^2));

    % 5. Store histories
    eta_true_hist(:,k) = eta_true;
    omega_true_hist(:,k) = omega_true;

    gyro_hist(:,k) = gyro_meas;
    accel_hist(:,k) = accel_meas;

    eta_acc_hist(:,k) = [phi_acc; theta_acc; NaN];

    eta_hat_hist(:,k) = eta_hat;

end

%% Plots

fcn_plots_attitude_estimator(time, eta_true_hist, eta_hat_hist, eta_acc_hist, gyro_hist, accel_hist);

%% Diagnostics

eta_error = eta_true_hist - eta_hat_hist;

fprintf('\n===== ATTITUDE ESTIMATOR DIAGNOSTICS =====\n')
fprintf('Test case: %s\n', test_case)
fprintf('Max phi error   = %.6f rad\n', max(abs(eta_error(1,:))))
fprintf('Max theta error = %.6f rad\n', max(abs(eta_error(2,:))))
fprintf('Max psi error   = %.6f rad\n', max(abs(eta_error(3,:))))
fprintf('Final phi error   = %.6f rad\n', eta_error(1,end))
fprintf('Final theta error = %.6f rad\n', eta_error(2,end))
fprintf('Final psi error   = %.6f rad\n', eta_error(3,end))
fprintf('==========================================\n')


%% ============================================================
% Local functions
% ============================================================

function [eta_true, omega_true] = fcn_attitude_truth(t, test_case)
%FCN_ATTITUDE_TRUTH Generate known true attitude and approximate body rates.
%
% eta_true   = [phi; theta; psi]
% omega_true = [p; q; r]
%
% For this first validation test, angles are small and smooth.
% We compute Euler angle rates analytically, then convert to body rates.

switch lower(test_case)

    case "roll"

        phi = 0.15*sin(0.8*t);
        theta = 0;
        psi = 0;

        phidot = 0.15*0.8*cos(0.8*t);
        thetadot = 0;
        psidot = 0;

    case "pitch"

        phi = 0;
        theta = 0.12*sin(0.7*t);
        psi = 0;

        phidot = 0;
        thetadot = 0.12*0.7*cos(0.7*t);
        psidot = 0;

    case "combined"

        phi = 0.15*sin(0.8*t);
        theta = 0.12*sin(0.7*t);
        psi = 0;

        phidot = 0.15*0.8*cos(0.8*t);
        thetadot = 0.12*0.7*cos(0.7*t);
        psidot = 0;

    otherwise
        error('Unknown test_case. Use "roll", "pitch", or "combined".')

end

eta_true = [phi; theta; psi];

eta_dot = [phidot; thetadot; psidot];

omega_true = fcn_body_rates_from_euler_rates(eta_true, eta_dot);

end


function omega = fcn_body_rates_from_euler_rates(eta, eta_dot)
%FCN_BODY_RATES_FROM_EULER_RATES Convert Euler rates to body rates.
%
% Uses:
% [p;q;r] = B(phi,theta)*[phidot;thetadot;psidot]

phi = eta(1);
theta = eta(2);

B = [1, 0, -sin(theta);
     0, cos(phi), sin(phi)*cos(theta);
     0, -sin(phi), cos(phi)*cos(theta)];

omega = B*eta_dot;

end


function sensors = fcn_sensor_attitude(eta_true, omega_true, g)
%FCN_SENSOR_ATTITUDE Ideal IMU model for attitude-only validation.
%
% No noise, no bias, no translational acceleration.

phi = eta_true(1);
theta = eta_true(2);
psi = eta_true(3);

R = fcn_rotation_matrix(phi, theta, psi);

% Ideal gyro measures true body rates.
sensors.gyro = omega_true;

% Ideal accelerometer in quasi-static case:
% f_b = R^T * [0;0;g]
sensors.accel = R' * [0; 0; g];

end


function eta_hat_next = fcn_estimator_attitude_complementary(eta_hat, gyro_meas, accel_meas, alpha, dt)
%FCN_ESTIMATOR_ATTITUDE_COMPLEMENTARY Complementary attitude filter.
%
% Gyro propagates attitude.
% Accelerometer corrects roll and pitch.
% Yaw is gyro-only.

phi_hat = eta_hat(1);
theta_hat = eta_hat(2);

% 1. Gyro propagation using exact Euler-rate mapping
E = [1, sin(phi_hat)*tan(theta_hat), cos(phi_hat)*tan(theta_hat);
     0, cos(phi_hat),                -sin(phi_hat);
     0, sin(phi_hat)/cos(theta_hat), cos(phi_hat)/cos(theta_hat)];

 
eta_dot_gyro = E*gyro_meas;

eta_gyro = eta_hat + eta_dot_gyro*dt;

% 2. Accelerometer roll/pitch estimate
fx = accel_meas(1);
fy = accel_meas(2);
fz = accel_meas(3);

phi_acc = atan2(fy, fz);
theta_acc = atan2(-fx, sqrt(fy^2 + fz^2));

% 3. Complementary blend
eta_hat_next = eta_gyro;

eta_hat_next(1) = alpha*eta_gyro(1) + (1-alpha)*phi_acc;
eta_hat_next(2) = alpha*eta_gyro(2) + (1-alpha)*theta_acc;

% 4. Yaw is gyro-only for now
eta_hat_next(3) = eta_gyro(3);

end


function R = fcn_rotation_matrix(phi, theta, psi)
%FCN_ROTATION_MATRIX Body-to-world rotation matrix.
%
% Convention:
% R = Rz(psi)*Ry(theta)*Rx(phi)

Rz = [cos(psi), -sin(psi), 0;
      sin(psi),  cos(psi), 0;
      0,         0,        1];

Ry = [cos(theta), 0, sin(theta);
      0,          1, 0;
     -sin(theta), 0, cos(theta)];

Rx = [1, 0,        0;
      0, cos(phi), -sin(phi);
      0, sin(phi),  cos(phi)];

R = Rz*Ry*Rx;

end


function fcn_plots_attitude_estimator(time, eta_true_hist, eta_hat_hist, eta_acc_hist, gyro_hist, accel_hist)
%FCN_PLOTS_ATTITUDE_ESTIMATOR Plot attitude estimator results.

%% Attitude truth vs estimate

figure

subplot(3,1,1)
plot(time, eta_true_hist(1,:), 'LineWidth', 2)
hold on
plot(time, eta_hat_hist(1,:), '--', 'LineWidth', 2)
plot(time, eta_acc_hist(1,:), ':', 'LineWidth', 2)
ylabel('\phi (rad)')
legend('true','estimate','accel-only','Location','best')
title('Roll Estimate')
grid on

subplot(3,1,2)
plot(time, eta_true_hist(2,:), 'LineWidth', 2)
hold on
plot(time, eta_hat_hist(2,:), '--', 'LineWidth', 2)
plot(time, eta_acc_hist(2,:), ':', 'LineWidth', 2)
ylabel('\theta (rad)')
legend('true','estimate','accel-only','Location','best')
title('Pitch Estimate')
grid on

subplot(3,1,3)
plot(time, eta_true_hist(3,:), 'LineWidth', 2)
hold on
plot(time, eta_hat_hist(3,:), '--', 'LineWidth', 2)
xlabel('Time (s)')
ylabel('\psi (rad)')
legend('true','estimate','Location','best')
title('Yaw Estimate')
grid on

%% Estimation errors

eta_error = eta_true_hist - eta_hat_hist;

figure
plot(time, eta_error(1,:), 'LineWidth', 2)
hold on
plot(time, eta_error(2,:), 'LineWidth', 2)
plot(time, eta_error(3,:), 'LineWidth', 2)
xlabel('Time (s)')
ylabel('Attitude Error (rad)')
legend('\phi - \hat{\phi}','\theta - \hat{\theta}','\psi - \hat{\psi}','Location','best')
title('Attitude Estimation Error')
grid on

%% Gyro measurements

figure
plot(time, gyro_hist(1,:), 'LineWidth', 2)
hold on
plot(time, gyro_hist(2,:), 'LineWidth', 2)
plot(time, gyro_hist(3,:), 'LineWidth', 2)
xlabel('Time (s)')
ylabel('Gyro Measurement (rad/s)')
legend('p_m','q_m','r_m','Location','best')
title('Ideal Gyro Measurements')
grid on

%% Accelerometer measurements

figure
plot(time, accel_hist(1,:), 'LineWidth', 2)
hold on
plot(time, accel_hist(2,:), 'LineWidth', 2)
plot(time, accel_hist(3,:), 'LineWidth', 2)
xlabel('Time (s)')
ylabel('Accelerometer Measurement (m/s^2)')
legend('f_x','f_y','f_z','Location','best')
title('Ideal Accelerometer Measurements')
grid on

end