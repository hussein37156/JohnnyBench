function sNext = ballStateFcn(s)
%BALLSTATEFCN Discrete-time hybrid state transition for UKF (dt = 0.01 s).

dt = 0.01;
sNext = propagateBallHybrid(s, dt);

end