function control = fcn_controller(state, ref, params)

%mass and gravity
g = params.g;
m = params.m;


%position, velocity, rotational angles, angular velocity of the drone 
r = state.r;
v = state.v;
eta = state.eta;
omega = state.omega;


%roll, pitch, yaw
phi = eta(1);
theta = eta(2);
psi = eta(3);


%Position-loop natural frequency and damping (modifiable) 
wn_pos = params.gains.wn_pos;
zeta_pos = params.gains.zeta_pos;

%Gains chosen from second-order design  
Kp_pos = diag(wn_pos.^2);
Kd_pos = diag(2*zeta_pos.*wn_pos);

%errors 
e_r = ref.r - r;
e_v = ref.v - v;

%acceleration commanded based on a_cmd = feedforward acceleration + PD
%feedbac
a_cmd = ref.a + Kp_pos*e_r + Kd_pos*e_v;

axc = a_cmd(1);
ayc = a_cmd(2);
azc = a_cmd(3);


%commanded horizontal acceleration into desired roll/pitch--- no control for yaw therefore psi is the same as reference 
thetad = axc/g;
phid = -ayc/g;
psid = ref.psi;

%desired roll and pitch 
phid = min(max(phid, -params.anglemax), params.anglemax);
thetad = min(max(thetad, -params.anglemax), params.anglemax);


%commanded thrust, with attitude compensation from cos(phi)*cos(theta)
Tcomm = m*(g + azc)/(cos(phi)*cos(theta));


%natural oscillation frequency and damping for attitude 
wn_att = params.gains.wn_att;
zeta_att = params.gains.zeta_att;


%Gains computed based on I*w^2 = torque for attitude 
Kp_att = diag([params.Ix; params.Iy; params.Iz].*(wn_att.^2));
Kd_att = diag(2*zeta_att.*[params.Ix; params.Iy; params.Iz].*wn_att);


eta_d = [phid; thetad; psid];
omega_d = [0;0;0];

%commanded torque 
tau_comm = Kp_att*(eta_d - eta) + Kd_att*(omega_d - omega);

control.T = Tcomm;
control.tau = tau_comm;
control.eta_d = eta_d;
control.a_cmd = a_cmd;

end