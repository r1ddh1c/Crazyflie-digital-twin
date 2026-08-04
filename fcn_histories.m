function history = fcn_histories(mode, history, k, t, state, ref, control, motor_cmd, motor_actual, actual_input, est, sensors, time)
% Usage:
%   history = fcn_histories('init', [], [], [], [], [], [], [], [], [], time);
%   history = fcn_histories('store', history, k, t, state, ref, control, motor_cmd, motor_actual, actual_input, []);

switch lower(mode)
    case 'init'
        n = length(time);
        history.time = time;
        % Actual states
        history.r = zeros(3,n);          % [x;y;z]
        history.v = zeros(3,n);          % [vx;vy;vz]
        history.eta = zeros(3,n);        % [phi;theta;psi]
        history.omega = zeros(3,n);      % [p;q;r]
        % References
        history.r_d = zeros(3,n);
        history.v_d = zeros(3,n);
        history.a_d = zeros(3,n);
        history.eta_d = zeros(3,n);
        % Control commands
        history.a_cmd = zeros(3,n);
        history.T_cmd = zeros(1,n);
        history.tau_cmd = zeros(3,n);
        % Actual force/torque after motor mixing and motor lag
        history.T_actual = zeros(1,n);
        history.tau_actual = zeros(3,n);
        % Motors
        history.motor_cmd = zeros(4,n);
        history.motor_actual = zeros(4,n);
        %sensors
        history.est_r = zeros(3,n);
        history.est_v = zeros(3,n);
        history.est_eta = zeros(3,n);
        history.est_omega = zeros(3,n);
        history.gyro = zeros(3,n);
        history.accel = zeros(3,n);
        history.z_range = zeros(1,n);
        history.flow = zeros(2,n);

        %raw velocities without Kalman filtering
        history.vz_raw = zeros(1,n);
        history.vx_raw = zeros(1,n);
        history.vy_raw = zeros(1,n);
    case 'store'
        %storing desired and actual states
        history.r(:,k) = state.r;
        history.v(:,k) = state.v;
        history.eta(:,k) = state.eta;
        history.omega(:,k) = state.omega;
        history.r_d(:,k) = ref.r;
        history.v_d(:,k) = ref.v;
        history.a_d(:,k) = ref.a;

        history.eta_d(:,k) = control.eta_d;
        history.a_cmd(:,k) = control.a_cmd;

        history.T_cmd(k) = control.T;
        history.tau_cmd(:,k) = control.tau;

        history.T_actual(k) = actual_input(1);
        history.tau_actual(:,k) = actual_input(2:4);

        history.motor_cmd(:,k) = motor_cmd;
        history.motor_actual(:,k) = motor_actual;
        
        history.est_r(:,k) = est.r;
        history.est_v(:,k) = est.v;
        history.est_eta(:,k) = est.eta;
        history.est_omega(:,k) = est.omega;
        
        history.gyro(:,k) = sensors.gyro;
        history.accel(:,k) = sensors.accel;
        history.z_range(k) = sensors.z_range;
        history.flow(:,k) = sensors.flow;
        history.vz_raw(k) = est.vz_raw;
        history.vx_raw(k) = est.vx_raw;
        history.vy_raw(k) = est.vy_raw;
        
    otherwise
        error('Unknown mode. Use ''init'' or ''store''.')

end

end