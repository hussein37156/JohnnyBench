function dxdt = manipulatorStateFcn(x,u,Bj,Dj)
persistent robot
if isempty(robot)
    robot = myRobotFcn();     % from writeAsFunction(robot,'myRobotFcn')
end
q   = x(1:7);
qd  = x(8:14);
tau = Bj*u - Dj*qd;
dxdt = [qd; forwardDynamics(robot, q, qd, tau)];
end