function ref = fcn_trajectory_cubic(t, params)

r0 = params.traj.r0;
rf = params.traj.rf;
tf = params.traj.tf;

if t <= tf
    s = t/tf;

    sigma = 3*s^2 - 2*s^3;
    sigmadot = (6*s - 6*s^2)/tf;
    sigmaddot = (6 - 12*s)/(tf^2);

    ref.r = r0 + (rf-r0)*sigma;
    ref.v = (rf-r0)*sigmadot;
    ref.a = (rf-r0)*sigmaddot;
else
    ref.r = rf;
    ref.v = [0;0;0];
    ref.a = [0;0;0];
end

ref.psi = 0;
ref.psidot = 0;

end