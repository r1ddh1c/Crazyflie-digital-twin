function eta_dot = fcn_euler_rates(eta, omega)

phi = eta(1);
theta = eta(2);

E = [1, sin(phi)*tan(theta), cos(phi)*tan(theta);
     0, cos(phi),           -sin(phi);
     0, sin(phi)/cos(theta), cos(phi)/cos(theta)];

eta_dot = E*omega;

end