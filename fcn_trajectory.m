function ref = fcn_trajectory(t, params)

waypoints = params.traj.waypoints; 

Tseg = params.traj.segment_time; %time per segment 

number_of_waypoints = size(waypoints, 1); 
number_of_segments = number_of_waypoints - 1; 
seg_idx = floor(t/Tseg) + 1;
seg_idx = min(seg_idx, number_of_segments);
total_traj_time = number_of_segments*Tseg;


if t < total_traj_time
    
    t_local =  t - (seg_idx - 1)*Tseg; 
    lambda = t_local/Tseg; 
    p0 = waypoints(seg_idx, :)';
    pf = waypoints(seg_idx + 1, :)';

    sigma = 3*lambda^2 - 2*lambda^3;
    sigmadot = (6*lambda - 6*lambda^2)/Tseg;
    sigmaddot = (6 - 12*lambda)/(Tseg^2);

    ref.r = p0 + (pf-p0)*sigma;
    ref.v = (pf-p0)*sigmadot;
    ref.a = (pf-p0)*sigmaddot;
else
    ref.r = waypoints(end, :)';
    ref.v = [0;0;0];
    ref.a = [0;0;0];
end

ref.psi = 0;
ref.psidot = 0;

end