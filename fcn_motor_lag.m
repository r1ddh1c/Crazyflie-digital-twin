function motor_actual = fcn_motor_lag(motor_cmd, motor_actual, params)

%adds a realisitic "motor command lag"
dt = params.dt;
tau_m = params.tau_m;

motor_actual = motor_actual + (dt/tau_m)*(motor_cmd - motor_actual);

end