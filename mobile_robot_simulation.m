%%  Differential Drive Robot Simulation
function mobile_robot_simulation(path)

%% Robot Kinematics
%{
kinematics answers: how motion happens geometrically: 
no mass, no inertia, no torque involved
%}

% Robot parameters
r = 0.05;                        % wheel radius (m)
L = 0.3;                         % wheel separation [axle length] (m)
dt_sim  = 0.1;                   % simulation time step

% Initial robot pose
x_r = 0; y_r = 0; theta_r = 0;
w_r_prev = 0; w_l_prev = 0;      % wheel velocities (m/s)

% Convert grid path → continuous workspace
scale = 0.2;
traj = [path(:,2)*scale, path(:,1)*scale];
max_follow_points = round(0.35 * size(traj,1));

% Create figure 
figure;
axis equal; grid on; hold on;
xlabel('X (m)'); ylabel('Y (m)');
title('Differential Drive Robot – Kinematic Simulation')

% Plot planned path clearly
plot(traj(:,1), traj(:,2), 'b--', 'LineWidth', 1.5);

fprintf('----Differential Drive Robot Kinematics--- \n');
for k = 1:max_follow_points

    % Waypoint tracking control
    dx = traj(k,1) - x_r;
    dy = traj(k,2) - y_r;
    rho = sqrt(dx^2 + dy^2);
    theta_d = atan2(dy, dx);
    dtheta = theta_d - theta_r;
    dtheta = atan2(sin(dtheta), cos(dtheta));

    % Simple stabilizing controller
    pos_tol   = 0.05;   % position tolerance
    angle_tol = 0.15;   % angle tolerance
 
    if rho < pos_tol
        v_des = 0; w_des = 0;
        continue;
    else
        % Normal controlled motion
        if abs(dtheta) > angle_tol
            % Gentle turning while moving
            v_des = 0.15;
            w_des = 0.6 * dtheta;

            if abs(w_des) < 0.25
                w_des = 0.25 * sign(w_des);
            end
        
        else
            % Straight motion
            v_des = 0.3; w_des = 0;
        end
    end
    v_des = min(v_des, 0.25);

    % Inverse kinematics: desired (v, omega) → wheel angular velocities
    w_r = (v_des + (L/2)*w_des) / r;
    w_l = (v_des - (L/2)*w_des) / r;

    % Angular accelerations (from kinematics, used for dynamics)
    alpha_r = (w_r - w_r_prev) / dt_sim;
    alpha_l = (w_l - w_l_prev) / dt_sim;

    w_r_prev = w_r; w_l_prev = w_l;
    

    % Forward kinematics: wheel angular velocities → robot pose update
    v = r/2 * (w_r + w_l);
    w = r/L * (w_r - w_l);

    x_r = x_r + v*cos(theta_r)*dt_sim;
    y_r = y_r + v*sin(theta_r)*dt_sim;
    theta_r = theta_r + w*dt_sim;

    % Print kinematics results 
    if mod(k, 10) == 0     % Print every 10th step to avoid flooding the console
        fprintf('Step %d | IK: [w_L=%.2f, w_R=%.2f] rad/s | FK: [v=%.2f m/s, w=%.2f rad/s]\n', ...
                k, w_l, w_r, v, w);
    end

    % Plot robot position
    plot(traj(:,1), traj(:,2), 'k--'); hold on   % planned path (faint)

    % Robot body
    robot_radius = 0.04;
    viscircles([x_r, y_r], robot_radius, 'Color','b');

    % Heading arrow
    quiver(x_r, y_r, cos(theta_r), sin(theta_r), 0.07, ...
       'LineWidth',2, 'Color','r');
    axis equal
    drawnow
end
fprintf('\n');


%% Robot Dynamics (Euler–Lagrange)
% dynamics answers: what torque is required to produce acceleration
fprintf('----Differential Drive Robot Dynamics (Euler–Lagrange)--- \n');

I_wheel = 0.02;   % wheel inertia (kg·m^2)

%{
NOTE:
Accelerations are computed numerically from kinematic wheel velocities.
Sudden velocity changes at waypoints can lead to large instantaneous
accelerations. Actuator and motor dynamics are not modeled here.
%}
% Forward Dynamics: torque from observed acceleration
tau_r = I_wheel * alpha_r;
tau_l = I_wheel * alpha_l;

%{
Robot-level angular acceleration computed from wheel angular accelerations
ω_dot = (r / L) * (α_r − α_l)  (Differential-drive dynamics)
%}
alpha_robot = (r / L) * (alpha_r - alpha_l);

%{
The forward dynamics results show large torques because wheel velocities 
change abruptly at waypoints, leading to high instantaneous angular 
acceleration.
%}
fprintf('Forward Dynamics (from kinematics):\n');
fprintf('α_r = %.3f rad/s^2  →  τ_r = %.4f Nm\n', alpha_r, tau_r);
fprintf('α_l = %.3f rad/s^2  →  τ_l = %.4f Nm\n', alpha_l, tau_l);
fprintf('Robot angular acceleration ω_dot = %.3f rad/s^2\n', alpha_robot);
fprintf('\n');

% Inverse Dynamics: required torque for desired acceleration
fprintf('Inverse Dynamics:\n');

alpha_r_des = 0.8; alpha_l_des = 0.6;    % desired angular accelerations

tau_r_req = I_wheel * alpha_r_des;
tau_l_req = I_wheel * alpha_l_des;

%{
Inverse dynamics shows that smooth desired accelerations require small 
torques, indicating that the robot is physically capable of the motion if
acceleration is properly limited.
%}
fprintf('Desired α_r = %.3f rad/s^2  →  τ_r = %.4f Nm\n', alpha_r_des, tau_r_req);
fprintf('Desired α_l = %.3f rad/s^2  →  τ_l = %.4f Nm\n', alpha_l_des, tau_l_req);
fprintf('------------------------------------------------\n');