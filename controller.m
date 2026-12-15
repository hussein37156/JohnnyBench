Bj = N*B;
Dj = N^2*D;

mpcobj = nlmpc(14,7,7);
mpcobj.Ts = ts_controller;

% Discrete prediction model and its Jacobian, compiled by build_mex.m
mpcobj.Model.IsContinuousTime = false;
mpcobj.Model.NumberOfParameters = 2;
mpcobj.Model.StateFcn     = @(x,u,Bj,Dj) manipulatorStateDT_mex(x,u,Bj,Dj,ts_controller);
mpcobj.Model.OutputFcn    = "manipulatorOutputFnc";
mpcobj.Jacobian.StateFcn  = @(x,u,Bj,Dj) manipulatorJacDT_mex(x,u,Bj,Dj,ts_controller);
mpcobj.Jacobian.OutputFcn = "manipulatorOutputJac";

mpcobj.PredictionHorizon = 5;    % 5 steps at 10 ms = 0.05 s ahead
mpcobj.ControlHorizon    = 1;    % one voltage per joint over the horizon
mpcobj.Optimization.SolverOptions.MaxIterations = 30;

% joint tracking against voltage changes. Voltages are scaled by 10 V so the
% solver sees angles and voltages of similar size; without it, it fails to converge.
mpcobj.Weights.OutputVariables          = 30*ones(1,7);
mpcobj.Weights.ManipulatedVariablesRate = ones(1,7);

% voltage limits, and joint limits taken from the robot model
for i = 1:7
    mpcobj.MV(i).Min = -48;
    mpcobj.MV(i).Max =  48;
    mpcobj.MV(i).ScaleFactor = 10;
    jointLimits = robot.Bodies{i}.Joint.PositionLimits;
    mpcobj.OV(i).Min = jointLimits(1);
    mpcobj.OV(i).Max = jointLimits(2);
end

% voltage that holds the start pose against gravity (used by the unit delays)
u_hold = Bj \ gravityTorque(robot, initial_config(:));

% catches function errors here, with a clear message
validateFcns(mpcobj, [initial_config(:); zeros(7,1)], u_hold, [], {Bj, Dj});

% found by block ID (1314), so it still works if the block is moved or renamed
mpcBlock = Simulink.ID.getFullName('robot_simulation:1314');
createParameterBus(mpcobj, mpcBlock, 'mpcParams', {Bj, Dj});
