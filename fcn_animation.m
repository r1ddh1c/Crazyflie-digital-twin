function fcn_animation(history, params)
%FCN_ANIMATION Animate the 3D Crazyflie simulation.

time = history.time;

r_hist = history.r;
eta_hist = history.eta;
r_d_hist = history.r_d;
l = params.l;
visual_scale = 3;
l_vis = visual_scale * params.l;



%% Body-frame motor locations for X-frame Crazyflie

motor_body = l_vis/sqrt(2) * [ ...
     1,  1,  0;   % motor 1: front-right
    -1,  1,  0;   % motor 2: back-right
    -1, -1,  0;   % motor 3: back-left
     1, -1,  0];  % motor 4: front-left

%% Figure setup


fig = figure;
fig.Position = [100 100 1126 876];
hold on
grid on
axis equal

xlabel('x (m)')
ylabel('y (m)')
zlabel('z (m)')
title('3D Crazyflie Animation')

plot3(r_d_hist(1,:), r_d_hist(2,:), r_d_hist(3,:), 'k--', 'LineWidth', 2)
plot3(r_hist(1,:), r_hist(2,:), r_hist(3,:), 'b', 'LineWidth', 2)

margin = 0.5;

xlim([min([r_hist(1,:), r_d_hist(1,:)])-margin, max([r_hist(1,:), r_d_hist(1,:)])+margin])
ylim([min([r_hist(2,:), r_d_hist(2,:)])-margin, max([r_hist(2,:), r_d_hist(2,:)])+margin])
zlim([0, max([r_hist(3,:), r_d_hist(3,:)])+margin])

view(35,25)

%% Drone graphics objects

drone_arm_13 = plot3(nan,nan,nan,'r','LineWidth',2);
drone_arm_24 = plot3(nan,nan,nan,'r','LineWidth',2);

motor_points = scatter3(nan,nan,nan,60,'o','filled', ...
    'MarkerFaceColor','b', ...
    'MarkerEdgeColor','b');

body_x_axis = quiver3(0,0,0,0,0,0,'LineWidth',1);
body_y_axis = quiver3(0,0,0,0,0,0,'LineWidth',1);
body_z_axis = quiver3(0,0,0,0,0,0,'LineWidth',1);

current_marker = scatter3(nan,nan,nan,120,'filled');

legend('Desired path','Actual path','Location','best')

%% Animation settings

skip = 3*max(1, round(0.03/params.dt));  % roughly 30 ms visual update
axis_scale = 0.15;

%% Animation loop
video = VideoWriter('crazyflie_square_flight.mp4', 'MPEG-4');
video.FrameRate = 90;
open(video);

for k = 1:skip:length(time)

    pos = r_hist(:,k);

    phi = eta_hist(1,k);
    theta = eta_hist(2,k);
    psi = eta_hist(3,k);

    R = fcn_rotation_matrix(phi, theta, psi);

    motor_world = zeros(4,3);

    for i = 1:4
        motor_world(i,:) = (pos + R*motor_body(i,:)')';
    end

    % Arms: motor 1 to 3 and motor 2 to 4
    set(drone_arm_13, ...
        'XData', [motor_world(1,1), motor_world(3,1)], ...
        'YData', [motor_world(1,2), motor_world(3,2)], ...
        'ZData', [motor_world(1,3), motor_world(3,3)])

    set(drone_arm_24, ...
        'XData', [motor_world(2,1), motor_world(4,1)], ...
        'YData', [motor_world(2,2), motor_world(4,2)], ...
        'ZData', [motor_world(2,3), motor_world(4,3)])

    % Motor points
    set(motor_points, ...
        'XData', motor_world(:,1), ...
        'YData', motor_world(:,2), ...
        'ZData', motor_world(:,3))

    % Body axes
    xb = R*[axis_scale;0;0];
    yb = R*[0;axis_scale;0];
    zb = R*[0;0;axis_scale];

    set(body_x_axis, ...
        'XData', pos(1), 'YData', pos(2), 'ZData', pos(3), ...
        'UData', xb(1), 'VData', xb(2), 'WData', xb(3))

    set(body_y_axis, ...
        'XData', pos(1), 'YData', pos(2), 'ZData', pos(3), ...
        'UData', yb(1), 'VData', yb(2), 'WData', yb(3))

    set(body_z_axis, ...
        'XData', pos(1), 'YData', pos(2), 'ZData', pos(3), ...
        'UData', zb(1), 'VData', zb(2), 'WData', zb(3))

    % Current center marker
    set(current_marker, ...
        'XData', pos(1), ...
        'YData', pos(2), ...
        'ZData', pos(3))

    drawnow
    frame = getframe(fig);
    writeVideo(video, frame);

end
close(video);
end