function state_dot = fcn_dynamics(state, actual_input, params)

T = actual_input(1);
tau = actual_input(2:4);

%states 
r = state.r;
v = state.v;
eta = state.eta;
omega = state.omega;

%angles 
phi = eta(1);
theta = eta(2);
psi = eta(3);

R = fcn_rotation_matrix(phi, theta, psi);

%transforming back to world frame 
a_world = R*[0;0;T]/params.m - [0;0;params.g];

I = params.I;

omega_dot = I \ (tau - cross(omega, I*omega));

eta_dot = fcn_euler_rates(eta, omega);

state_dot.r = v;
state_dot.v = a_world;
state_dot.eta = eta_dot;
state_dot.omega = omega_dot;

end