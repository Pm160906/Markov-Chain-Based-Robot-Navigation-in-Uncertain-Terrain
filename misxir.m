clc; clear; close all;
rng(42);                % To minimize randomness

%% Configuration
N = 10; M = 10;         % Define a 10x10 grid world
% defines discrete state space

% Starting position (top-left) and goal (bottom-right) [grid coordinates]
start = [1, 1]; 
goal  = [10, 10];

max_steps = 400;         % Maximum number of steps allowed for the robot

% Base movement cost and additional risk penalty for slipping
base_cost = 1;
risk_cost = 5;

%{ 
Initial (unknown) hazard probabilities [robot does not know the 
environment initially]
%}
slip = 0.05 + 0.10 * rand(N, M);    % Probability of unintended motion
slow = 0.05 + 0.10 * rand(N, M);    % Probability of slow motion
%{ 
the probabilities are bounded between 5% and 15% to introduce uncertainty 
without overwhelming control.
%} 

% Learning rates (used as WLS confidence growth)
visit = zeros(N, M);      % Visit counter for each cell 

% Possible actions: down, up, right, left
actions = [ 1 0; -1 0; 0 1; 0 -1 ];
numA = size(actions,1);

%% Storage variables
pos = start;              % Current position of the robot
path = pos;               % Stores the path taken by the robot

event_log = [];           % Logs slip / slow / normal events


%% Main Loop: Markov Decision Process
for step = 1:max_steps
    % stop if goal is reached
    if isequal(pos, goal)
        fprintf("Reached goal in %d steps\n", step);
        break;
    end

    x = pos(1); y = pos(2);     % Current cell coordinates

    % Decision step: choose action that minimizes EXPECTED cost
    costs = zeros(numA,1);

    % Compute expected cost for each possible action
    for a = 1:numA
        costs(a) = expected_cost(pos, actions(a,:), slip, slow, ...
                                 base_cost, risk_cost, N, M);
    end

    % Choose action with minimum expected cost
    [~, idx] = min(costs);
    action = actions(idx,:);

    % Markov Stochastic Transition
    % Even with same action, next state is random
    r = rand();
    P_slip = slip(x,y);
    P_slow = slow(x,y);
    P_ok   = max(0, 1 - P_slip - P_slow);

    if r < P_slip
        % Slip: control fails → random direction
        slips = [ 1 0; -1 0; 0 1; 0 -1 ];
        action_exec = slips(randi(4),:);
        event = 1;    % slip

    elseif r < (P_slip + P_slow)
        % Slow: robot fails to move → stay
        action_exec = [0 0];
        event = 2;    % slow

    else
        % Intended move
        action_exec = action;
        event = 0;    % normal
    end

    newpos = pos + action_exec;    % Update position

    % Boundaries (ensure robot stays inside the grid)
    newpos(1) = min(max(newpos(1),1),N);
    newpos(2) = min(max(newpos(2),1),M);

    
    % WLS-inspired Online Learning → incremental estimation
    % Each visit increases confidence in probability estimates
    visit(x,y) = visit(x,y) + 1;
    w = visit(x,y);   % Weight ∝ number of observations

    % Update slip probability as Bernoulli parameter
    if event == 1
        slip(x,y) = wls_update(slip(x,y), 1, w);
    else
        slip(x,y) = wls_update(slip(x,y), 0, w);
    end

    % Update slow probability independently
    if event == 2
        slow(x,y) = wls_update(slow(x,y), 1, w);
    else
        slow(x,y) = wls_update(slow(x,y), 0, w);
    end

    % Normalize probabilities (to keep them physically valid)
    s = slip(x,y) + slow(x,y);
    if s > 0.95
        slip(x,y) = slip(x,y) / s * 0.95;
        slow(x,y) = slow(x,y) / s * 0.95;
    end

    % Update State
    pos = newpos;
    path(end+1,:) = pos;
    event_log(end+1) = event;
end


%% Visualization
% learned terrain risk maps + executed path

figure('Position',[100 100 1200 400])

subplot(1,3,1)
imagesc(slip)
title("Learned Slip Probability")
colormap(subplot(1,3,1), parula); axis equal tight

subplot(1,3,2)
imagesc(slow)
title("Learned Slow Probability")
colormap(subplot(1,3,2), parula); axis equal tight

subplot(1,3,3)
imagesc(zeros(N,M)); hold on
plot(path(:,2), path(:,1), 'ko-', 'LineWidth', 2)
plot(start(2), start(1), 'go', 'MarkerSize', 12, 'LineWidth', 3)
plot(goal(2), goal(1), 'ro', 'MarkerSize', 12, 'LineWidth', 3)
title("Robot Path (Markov Decision)")
axis equal tight

%% Functions
% Computes E[cost | action] using transition probabilities
function J = expected_cost(pos, action, slip, slow, BASE, RISK, N, M)

    x = pos(1); y = pos(2);
    nx = x + action(1);
    ny = y + action(2);

    p_slip = slip(x,y);
    p_slow = slow(x,y);
    p_ok   = max(0, 1 - p_slip - p_slow);

    % Boundary penalty - penalize actions that hit walls
    if nx < 1 || nx > N || ny < 1 || ny > M
        boundary_penalty = 5;
    else
        boundary_penalty = 0;
    end

    % Expected cost calculation
    J = ...
        p_ok   * BASE + ...                % Successful motion
        p_slow * (2 * BASE) + ...          % Wasted timestep
        p_slip * (BASE + RISK) + ...       % Risk-induced deviation
        boundary_penalty;
end

function p_new = wls_update(p_old, obs, w)
    %{ 
    obs ∈ {0,1} → Bernoulli observation
    w increases estimator confidence with repeated visits
    %}
    X = 1;
    W = w;
    y = obs;

    p_new = (X' * W * X) \ (X' * W * y);
    p_new = 0.8 * p_old + 0.2 * p_new;   % smoothing
    p_new = min(max(p_new,0),1);
end

mobile_robot_simulation(path);