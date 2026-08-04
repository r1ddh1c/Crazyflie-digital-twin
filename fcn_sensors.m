function sensors = fcn_sensors(state, state_dot, params) 
g = params.g;
eta = state.eta; 
phi = eta(1); 
theta = eta(2); 
psi = eta(3); 
r = state.r; 
v = state.v; 
%% gyro calculations 
R = fcn_rotation_matrix(phi, theta, psi); 
% omega_m = state.omega; 
gw = [0; 0; -g]; 
aw = state_dot.v; 
fb = R'*(aw - gw); 
z_range = r(3)/(cos(phi)*cos(theta));
z_range = max(z_range, 0);
vb = R'*v;

%to prevent zero division 
z_eff = max(r(3), params.sensor.min_flow_height);

flow_x = vb(1)/z_eff;
flow_y = vb(2)/z_eff;

% with noise 
omega_m = state.omega + params.sensor.gyro_bias + params.sensor.gyro_noise_std*randn(3,1);
fb = fb + params.sensor.accel_bias + params.sensor.accel_noise_std*randn(3,1);
z_range = z_range + params.sensor.range_noise_std*randn;
flow_x = flow_x + params.sensor.flow_noise_std*randn;
flow_y = flow_y + params.sensor.flow_noise_std*randn; 

% allocation 
sensors.gyro = omega_m;
sensors.accel = fb;
sensors.z_range = z_range; 
sensors.flow = [flow_x; flow_y]; 
sensors.rotation = R; 
sensors.aw = aw; 
end 

