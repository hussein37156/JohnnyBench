function xn = manipulatorStateDT(x,u,Bj,Dj,Ts) %#codegen
% One discrete step of the arm. Motor damping is treated implicitly, because
% the fastest modes (about 1e4 rad/s) are far too stiff for a 10 ms step.
persistent robot
if isempty(robot)
    robot = myRobotFcn();
end
q   = x(1:7);
qd  = x(8:14);
W   = massMatrix(robot,q) + Ts*Dj;
h   = velocityProduct(robot,q,qd) + gravityTorque(robot,q);
qdn = qd + Ts*(W \ (Bj*u - Dj*qd - h));
xn  = [q + Ts*qdn; qdn];
end
