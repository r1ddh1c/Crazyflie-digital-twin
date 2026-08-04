clear; clc; close all;


params = fcn_params();

time = 0:params.dt:params.tfinal;

%state initialization 
state = params.initial_state;

%estimate initialization 
est.r = state.r;
est.v = state.v;
est.eta = state.eta;
est.omega = state.omega;
est.gyro_bias = [0; 0; 0];
est.z_hat = state.r(3);
motor_actual = params.hover_motor_thrust * ones(4,1);

%Kalman filter initialization 
est.kf_z.x = [state.r(3); state.v(3)];
est.kf_z.P = params.kz.P0;

est.kf_x.x = [state.r(1); state.v(1)];
est.kf_x.P = params.kx.P0;

est.kf_y.x = [state.r(2); state.v(2)];
est.kf_y.P = params.ky.P0;

%stores the states over the duration of the simulation 
history = fcn_histories('init', [], [], [], [], [], [], [], [], [], [], [], time);

for k = 1:length(time)

    t = time(k);
    
    %reference trajectory 
    ref = fcn_trajectory(t, params);

    control = fcn_controller(state, ref, params);

    motor_cmd = fcn_motor_mixing(control, params);
    
    %adding motor lag, noises 
    motor_actual = fcn_motor_lag(motor_cmd, motor_actual, params);
    
    
    actual_input = params.M * motor_actual;

    state_dot = fcn_dynamics(state, actual_input, params);

    sensors = fcn_sensors(state, state_dot, params);
    

    %state estimator 
    est = fcn_estimator(sensors, est, state, params);

    

    history = fcn_histories('store', history, k, t, state, ref, control, ...
                            motor_cmd, motor_actual, actual_input, est, sensors, []);

    state = integrate_state(state, state_dot, params.dt);
   

end
diagnostics = fcn_diagnostics(history, params); 
fcn_plots(history, params);
fcn_animation(history, params);