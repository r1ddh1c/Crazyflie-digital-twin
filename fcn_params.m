function params = fcn_params()

params.m = 0.027;
params.g = 9.81;

%Inertia 
params.Ix = 1.4e-5;
params.Iy = 1.4e-5;
params.Iz = 2.2e-5;
params.I = diag([params.Ix, params.Iy, params.Iz]);

%model inertial terms 
params.l = 0.046;
params.a_arm = params.l/sqrt(2);
params.kpsi = 0.002;

a = params.a_arm;
kpsi = params.kpsi;


params.M = [1,  1,  1,  1;
            a,  a, -a, -a;
           -a,  a,  a, -a;
            kpsi, -kpsi, kpsi, -kpsi];

params.dt = 0.005;
params.tfinal = 50;

params.anglemax = 0.3;
params.Tmax_motor = 0.5*params.m*params.g;

params.tau_m = 0.05;
params.hover_motor_thrust = params.m*params.g/4;

params.initial_state.r = [0;0;0];
params.initial_state.v = [0;0;0];
params.initial_state.eta = [0;0;0];
params.initial_state.omega = [0;0;0];


%desired trajectory 
params.traj.r0 = [0;0;0];
params.traj.rf = [1.5;2;2.5];

%designing a waypoint trajectory: 
params.traj.waypoints = [
             0, 0, 0;
             0, 0, 0.5; 
             1, 0, 0.5; 
             1, 1, 0.5; 
             0, 1, 0.5;
             0, 0, 0.5];
params.traj.segment_time = 8; 
params.traj.tf = 100;
params.sensor.min_flow_height = 0.05; 
params.gains.wn_pos = [0.8;0.8;1.5];
params.gains.zeta_pos = [0.8;0.8;1.0];

params.gains.wn_att = [3.5;3.5;1.5];
params.gains.zeta_att = [0.8;0.8;0.8];

params.estimator.alpha = 0.995;
params.estimator.beta = 0.99; 





%checking for no noise 
% params.sensor.gyro_bias = [0;0;0];
% params.sensor.gyro_noise_std = 0;
% params.sensor.accel_noise_std = 0;
% params.sensor.range_noise_std = 0;
% params.sensor.flow_noise_std = 0;
% params.sensor.accel_bias = [0; 0; 0];

%adding noise terms for sensors   
params.sensor.gyro_bias = [0.005; -0.003; 0.008];
params.sensor.gyro_noise_std = 0;

params.sensor.accel_bias = [0; 0; 0];
params.sensor.accel_noise_std = 0.005;
params.sensor.range_noise_std = 0.01;
params.sensor.flow_noise_std = 0.01; 
params.sensor.flow_velocity_noise_std = 0.05; 
%Kalman filtering 

params.kz.Q = diag([1e-5, 1e-3]); %prediction/model uncertainty 
params.kz.R = params.sensor.range_noise_std^2; % Measurement noise covariance
params.kz.P0 = diag([0.01, 0.1]); % Initial estimation error covariance

params.kx.Q = diag([1e-4, 1e-2]);
params.kx.R = params.sensor.flow_velocity_noise_std^2;
params.kx.P0 = diag([0.01, 0.1]);

params.ky.Q = diag([1e-4, 1e-2]);
params.ky.R = params.sensor.flow_velocity_noise_std^2;
params.ky.P0 = diag([0.01, 0.1]);
 
end