function [catch_xyz, info, plog] = ball_catch_planner(ukf, XU, ball_origin, p_init, robotCfg, opts)
%BALL_CATCH_PLANNER  Ball catch-point estimation + path planning for the robot arm.
%
%  [catch_xyz, info, plog] = ball_catch_planner(ukf, XU, ball_origin, p_init, robotCfg, opts)
%
%  INPUTS
%   ukf         : UKF estimate of the ball. Either the logged timeseries (6 states)
%                 or a time vector [N x 1] (then give the states in XU).
%   XU          : [N x 6] UKF states [px py pz vx vy vz] in the BALL frame ([] if ukf is a timeseries)
%   ball_origin : [3 x 1] position of the ball-model frame origin (launcher) in the ROBOT frame [m]
%   p_init      : [3 x 1] start position of the arm tip (initial_pose) [m]
%   robotCfg    : struct (or []) with fields robot, tip_transformation, initial_config,
%                 K, Kp, gear, ts_trajectory   (all optional; [] = no IK check)
%   opts        : struct (or []) to override any planner setting (see section 1)
%
%  OUTPUTS
%   catch_xyz   : [M x 4] [t x y z] Cartesian target for the robot model (From Workspace)
%   info        : final decision: found, tc (catch time), pc (catch point), vc (ball velocity), t_decided
%   plog        : log per planning tick (planned tc / pc, predicted tip, lock flag, settings)

%% 0) Read the UKF estimate --------------------------------------------------
if isa(ukf, 'timeseries')
    tU = ukf.Time(:);
    XU = squeeze(ukf.Data);
else
    tU = ukf(:);
end
if size(XU, 1) == 6 && size(XU, 2) == numel(tU) && numel(tU) ~= 6
    XU = XU.';
end
XU(:, 1:3) = XU(:, 1:3) + ball_origin(:).';
p_init = p_init(:);

%% 1) Settings: defaults -> values from robotCfg -> user opts -----------------
o = struct('h', 0.04, 'delay', 0.04, 'tau', 0.377, 't_start', 0.10, 't_wait', 0.04, ...
    't_lock', 0.12, 'd_over', 0.30, 'r_hold', 0.01, 'z_min', 0.20, 'z_max', 0.90, ...
    'zc_min', 0.10, 'rxy_min', 0.20, 'rxy_max', 0.80, 'w_v', 0.02, 'w_t', 0.05, ...
    'w_s', 0.50, 'dt_cand', 0.01, 'horizon', 1.5, 'g', 9.80665, 't_end', tU(end), ...
    'ik_weights', [0.3 0.3 0.3 10 10 10], 'ik_tol', 0.005, 'ee_name', 'Body7', 'plot', false);
hasRob = nargin >= 5 && isstruct(robotCfg);
if hasRob && isfield(robotCfg, 'K')
    Kp = 50;   if isfield(robotCfg, 'Kp'),   Kp   = robotCfg.Kp;   end
    gear = 100; if isfield(robotCfg, 'gear'), gear = robotCfg.gear; end
    o.tau = gear*max(robotCfg.K)/Kp;
end
if hasRob && isfield(robotCfg, 'ts_trajectory')
    o.h = robotCfg.ts_trajectory;  o.delay = robotCfg.ts_trajectory;
end
if nargin >= 6 && isstruct(opts)
    f = fieldnames(opts);
    for i = 1:numel(f), o.(f{i}) = opts.(f{i}); end
end
assert(o.delay <= o.h, 'opts.delay must not exceed opts.h');

%% 2) Optional inverse-kinematics reachability check -------------------------
useIK = hasRob && isfield(robotCfg, 'robot') && ~isempty(robotCfg.robot);
if useIK
    rob = robotCfg.robot;
    ik  = inverseKinematics('RigidBodyTree', rob);
    ik.SolverParameters.MaxIterations = 300;
    tipT = eye(4);
    if isfield(robotCfg, 'tip_transformation'), tipT = robotCfg.tip_transformation; end
    qg = homeConfiguration(rob);
    if isfield(robotCfg, 'initial_config')
        qg = robotCfg.initial_config;
        if strcmp(rob.DataFormat, 'column'), qg = qg(:); else, qg = qg(:).'; end
    end
end

%% 3) Receding-horizon planning loop -----------------------------------------
ticks = (0:o.h:o.t_end).';
nT    = numel(ticks);
cmd   = repmat(p_init.', nT, 1);
plog  = struct('t', ticks, 'tc', nan(nT,1), 'pc', nan(nT,3), 'ratio', nan(nT,1), ...
               'p_pred', nan(nT,3), 'locked', false(nT,1));
info  = struct('found', false, 'tc', NaN, 'pc', nan(3,1), 'vc', nan(3,1), 't_decided', NaN);
p_pred = p_init;  c_prev = p_init;
prev_pc = [];  locked = false;  pc_lock = [];  tc_lock = inf;

for k = 1:nT
    t = ticks(k);
    p_act = c_prev + (p_pred - c_prev)*exp(-o.delay/o.tau);
    c = c_prev;
    if locked
        m1 = floor((tc_lock - o.t_wait - (t + o.delay))/o.h + 1e-9);
        if m1 >= 1
            c = p_act + (pc_lock - p_act)/(1 - exp(-m1*o.h/o.tau));
        else
            c = pc_lock;
        end
    elseif t >= o.t_start - 1e-9
        iu = find(tU <= t + 1e-9, 1, 'last');
        if ~isempty(iu)
            xh    = XU(iu, :).';
            t_act = t + o.delay;
            tc    = (t_act + o.t_wait : o.dt_cand : t + o.horizon);
            tb = tc - t;
            P  = xh(1:3) + xh(4:6)*tb + [0; 0; -0.5*o.g]*tb.^2;
            V  = xh(4:6) + [0; 0; -o.g]*tb;
            m     = floor((tc - o.t_wait - t_act)/o.h + 1e-9);
            T_arr = max(m, 0)*o.h;
            Dp    = P - p_act;
            ratio = 1 ./ (1 - exp(-T_arr/o.tau));
            ratio(vecnorm(Dp) < o.r_hold) = 1;
            C     = p_act + Dp.*ratio;
            rP = vecnorm(P(1:2,:));  rC = vecnorm(C(1:2,:));
            ok = P(3,:) >= o.z_min  & P(3,:) <= o.z_max  & rP >= o.rxy_min & rP <= o.rxy_max & ...
                 C(3,:) >= o.zc_min & C(3,:) <= o.z_max  & rC >= o.rxy_min & rC <= o.rxy_max & ...
                 vecnorm(C - P) <= o.d_over;
            J = vecnorm(C - p_act) + o.w_v*vecnorm(V) + o.w_t*tb;
            if ~isempty(prev_pc), J = J + o.w_s*vecnorm(P - prev_pc); end
            J(~ok) = inf;
            [~, order] = sort(J);
            kb = 0;
            for j = order(1:min(5, numel(order)))
                if ~isfinite(J(j)), break; end
                if useIK
                    reach = true;
                    for pt = [P(:,j), C(:,j)]
                        Tt = trvec2tform(pt.')*tipT;
                        q  = ik(o.ee_name, Tt, o.ik_weights, qg);
                        Tq = getTransform(rob, q, o.ee_name);
                        if norm(Tq(1:3,4) - Tt(1:3,4)) < o.ik_tol, qg = q; else, reach = false; break; end
                    end
                    if ~reach, continue; end
                end
                kb = j;  break
            end
            if kb > 0
                prev_pc = P(:, kb);
                plog.tc(k) = tc(kb);  plog.pc(k,:) = P(:,kb).';  plog.ratio(k) = ratio(kb);
                info = struct('found', true, 'tc', tc(kb), 'pc', P(:,kb), 'vc', V(:,kb), 't_decided', t);
                if m(kb) <= 0, c = P(:,kb); else, c = C(:,kb); end
                if tc(kb) - t <= o.t_lock
                    locked = true;  pc_lock = P(:,kb);  tc_lock = tc(kb);
                end
            elseif ~isempty(prev_pc)
                c = prev_pc;
            end
        end
    end
    cmd(k,:)         = c.';
    plog.p_pred(k,:) = p_pred.';
    plog.locked(k)   = locked;
    p_pred = c + (p_act - c)*exp(-(o.h - o.delay)/o.tau);
    c_prev = c;
end

%% 4) Outputs --------------------------------------------------------------
catch_xyz     = [ticks, cmd];
plog.settings = o;
plog.XU_robot = XU;
if o.plot
    figure('Name', 'ball_catch_planner');  hold on;  grid on;  axis equal;  view(40, 20);
    plot3(XU(:,1), XU(:,2), XU(:,3), 'm.');
    plot3(cmd(:,1), cmd(:,2), cmd(:,3), 'c--o');
    plot3(plog.p_pred(:,1), plog.p_pred(:,2), plog.p_pred(:,3), 'b-', 'LineWidth', 2);
    plot3(plog.pc(:,1), plog.pc(:,2), plog.pc(:,3), 'kx', 'MarkerSize', 8);
    xlabel('x [m]');  ylabel('y [m]');  zlabel('z [m]');
    legend('UKF ball estimate', 'command to IK', 'predicted tip', 'planned catch points');
end
end