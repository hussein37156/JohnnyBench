% armAccel.m  (regular file on the MATLAB path)
function ddq = armAccel(X, v, B, D)
persistent robot
if isempty(robot)
    robot = evalin('base','robot');
    robot.DataFormat = 'column';
end
m   = size(X,2);
ddq = zeros(7,m);
for j = 1:m
    q  = X(1:7,j);
    dq = X(8:14,j);
    M  = massMatrix(robot, q);                       % + diag(N.^2.*Jm) if you model rotor inertia
    h  = inverseDynamics(robot, q, dq, zeros(7,1));  % = C*dq + G in one pass
    ddq(:,j) = M \ (B*v - D*dq - h);
end
end