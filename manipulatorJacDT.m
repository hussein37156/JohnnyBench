function [A,Bmv] = manipulatorJacDT(x,u,Bj,Dj,Ts) %#codegen
% Jacobians of manipulatorStateDT: A = dxn/dx (14x14), Bmv = dxn/du (14x7)
persistent robot
if isempty(robot)
    robot = myRobotFcn();
end
q   = x(1:7);
qd  = x(8:14);
W   = massMatrix(robot,q) + Ts*Dj;
h   = velocityProduct(robot,q,qd) + gravityTorque(robot,q);
a   = W \ (Bj*u - Dj*qd - h);
dIDdq = zeros(7);               % d/dq  of M(q)*a + C(q,qd)*qd + g(q), a held fixed
dCdqd = zeros(7);               % d/dqd of the velocity torque
d = 1e-6;
for j = 1:7
    e = zeros(7,1); e(j) = 1;
    dIDdq(:,j) = (inverseDynamics(robot,q+d*e,qd,a) ...
                - inverseDynamics(robot,q-d*e,qd,a)) / (2*d);
    % quadratic in qd, so a central difference is exact for any step
    dCdqd(:,j) = (velocityProduct(robot,q,qd+e) ...
                - velocityProduct(robot,q,qd-e)) / 2;
end
Vq  = -Ts*(W \ dIDdq);
Vv  = eye(7) - Ts*(W \ (dCdqd + Dj));
Vu  = Ts*(W \ Bj);
A   = [eye(7) + Ts*Vq, Ts*Vv; Vq, Vv];
Bmv = [Ts*Vu; Vu];
end
