function kalman = fcn_kalman(kf_prev, z_meas, az, model, params)

dt = params.dt;

A = [1 dt;
     0 1];

B = [0.5*dt^2;
     dt];



H = model.H; 
Q = model.Q; 
R = model.R; 

x_prev = kf_prev.x;
P_prev = kf_prev.P;

% Prediction
x_pred = A*x_prev + B*az;
P_pred = A*P_prev*A' + Q;

% Correction
residual = z_meas - H*x_pred;
S = H*P_pred*H' + R;
K = P_pred*H'/S;

x_new = x_pred + K*residual;
P_new = (eye(2) - K*H)*P_pred;

%storing the states 

kalman.x = x_new;
kalman.P = P_new;
kalman.K = K;
kalman.residual = residual;

end