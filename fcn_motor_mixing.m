function motor_cmd = fcn_motor_mixing(control, params)
%converts 1 thrust command into 4 indiviudal motor commands 
control_cmd = [control.T; control.tau];

motor_cmd = params.M \ control_cmd;

%saturation limits 0, Tmax
motor_cmd = min(max(motor_cmd, 0), params.Tmax_motor);

end