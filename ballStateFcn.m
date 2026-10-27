function sNext = ballStateFcn(s)

dt = 0.01;
g = 9.81;

sNext = [
    s(1) + s(4)*dt;
    s(2) + s(5)*dt;
    s(3) + s(6)*dt - 0.5*g*dt^2;
    s(4);
    s(5);
    s(6) - g*dt
    ];

end