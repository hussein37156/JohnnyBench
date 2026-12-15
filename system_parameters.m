%% System Parameters (Robot + Ball)
% Unified parameter file for the JohnnyBench ball-catching robot system.

%% Robot Parameters
initial_config = [0 0 0 -pi/2 0 pi/2 0];
initial_pose   = [0.661444757303311 0.001196956756670 0.623288667002036];

% Motor electrical and mechanical parameters
R = [6.28 6.28 6.28 6.28 29.3 29.3 29.3];
K = [0.1833 0.1833 0.1833 0.1833 0.1528 0.1528 0.1528];
N = 100 * eye(7);
B = diag(K ./ R);
D = diag(K .* K ./ R);

% Sample times [s]
ts_trajectory = 0.01;
ts_encoder    = 0.01;
ts_controller = 0.01;
load robot_tree.mat
load basket_point_cloud.mat

%% Ball Parameters
ball_raduis = 3.75; % cm
ball_mass   = 149;  % g
