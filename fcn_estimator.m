function est = fcn_estimator(sensors, est_prev, state, params) 

 
eta = est_prev.eta;
dt = params.dt;
alpha = params.estimator.alpha; %complementary filter 
beta = params.estimator.beta; 
phi = eta(1); 
theta = eta(2); 
psi = eta(3);  
fb = sensors.accel; 
fx = fb(1); 
fy = fb(2); 
fz = fb(3); 
  
%angle estimates 
theta_acc = atan2(-fx, sqrt(fy^2 + fz^2)); 
phi_acc = atan2(fy, fz); 
omega_gyro = sensors.gyro - est_prev.gyro_bias; 
eta_dot = fcn_euler_rates(eta, omega_gyro); 
eta_gyro = eta + eta_dot*dt;

eta_hat = eta_gyro;

eta_hat(1) = alpha*eta_gyro(1) + (1-alpha)*phi_acc;
eta_hat(2) = alpha*eta_gyro(2) + (1-alpha)*theta_acc;
eta_hat(3) = eta_gyro(3);


%position estimates 
z_meas = sensors.z_range*cos(eta_hat(1))*cos(eta_hat(2)); 


%% Updates 
% Start from previous estimate
est = est_prev;
% Update attitude
est.eta = eta_hat;
est.omega = omega_gyro;

%adding a compementary filter to reduce noise in range measurement 
%z_hat = beta*est_prev.r(3) + (1-beta)*z_hat; 
vbx_hat = z_meas*sensors.flow(1); 
vby_hat = z_meas*sensors.flow(2);
%rotating back to world frame 
R_hat = fcn_rotation_matrix(eta_hat(1), eta_hat(2), eta_hat(3));
vb_hat = [vbx_hat; vby_hat; 0];
vw_hat = R_hat*vb_hat;
vx_raw = vw_hat(1);
vy_raw = vw_hat(2); 
vz_raw = (z_meas - est_prev.r(3))/dt;  %raw differentiation





%% modeling H, Q, R for kalman filtering for altitude, and planar velocities 

%model Z 
model_z.H = [1 0];
model_z.Q = params.kz.Q;
model_z.R = params.kz.R;
est.kf_z = fcn_kalman(est_prev.kf_z, z_meas, sensors.aw(3), model_z, params);
%position z and velocity z
z_hat = est.kf_z.x(1);
vz_hat = est.kf_z.x(2);
est.r(3) = z_hat;
est.v(3) = vz_hat;

%model X 
model_x.H = [0 1];
model_x.Q = params.kx.Q;
model_x.R = params.kx.R;
est.kf_x = fcn_kalman(est_prev.kf_x, vx_raw, sensors.aw(1), model_x, params);
%position x and velocity x 
est.r(1) = est.kf_x.x(1);
est.v(1) = est.kf_x.x(2);

%model Y 
model_y.H = [0 1];
model_y.Q = params.ky.Q;
model_y.R = params.ky.R;
est.kf_y = fcn_kalman(est_prev.kf_y, vy_raw, sensors.aw(2), model_y, params);
%position y and velocity y
est.r(2) = est.kf_y.x(1);
est.v(2) = est.kf_y.x(2);

%x-y planar positions 
%est.r(1) = est_prev.r(1) + vx_hat*dt;  --> if not using kalman 
%est.r(2) = est_prev.r(2) + vy_hat*dt;
%velocities without kalman (for comparision) 
est.vx_raw = vx_raw; 
est.vy_raw = vy_raw;
est.vz_raw = vz_raw;
end 


    
 
    

