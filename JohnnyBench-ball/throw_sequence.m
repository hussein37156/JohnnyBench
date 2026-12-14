% Sequence of throws for one continuous simulation (run after ball_parameters).
% Each row: launch point of the ball's resting position [x y z] (m) and launch velocity [vx vy vz] (m/s).
%            start [x y z]      velocity [vx vy vz]      label
throws = {
    [0 0 1],      [1.0  0.0 2.0], 'default'
    [0 0 1],      [1.0  0.3 2.0], 'right 0.3'
    [0 0 1],      [1.0 -0.3 2.0], 'left 0.3'
    [0 0 1],      [1.0  0.6 2.0], 'right 0.6'
    [0 0 1],      [1.0 -0.6 2.0], 'left 0.6'
    [0 0 1],      [1.2  0.0 1.5], 'flat'
    [0 0 1],      [1.5  0.0 1.5], 'fast flat'
    [0 0 1],      [0.8  0.0 2.5], 'high lob'
    [0 0 1],      [0.7  0.0 3.0], 'very high lob'
    [0 0 1],      [0.6  0.2 2.0], 'short'
    [0 0 1],      [1.0  0.4 2.5], 'right lob'
    [0 0 1],      [1.3 -0.3 1.8], 'left fast'
    [0 0.4 1],    [1.0 -0.4 2.0], 'start right, cross'
    [-0.3 0 0.8], [1.2  0.0 2.6], 'start back, low'
};

% ball centre at release (the ball sits ball_raduis above the start point, as in a single throw)
throw_p = cell2mat(throws(:,1)) + [0 0 ball_raduis/100];
throw_v = cell2mat(throws(:,2));
throw_names = string(throws(:,3));

% timing of each throw cycle (s)
T_reposition = 0.5;    % launcher carries the ball to the wind-up point, robot returns home
T_runup      = 0.15;   % launcher guides the ball along the start of its flight path
T_flight     = 1.0;    % free flight: track, plan, catch, hold
T_cycle      = T_reposition + T_runup + T_flight;
T_return     = 0.5;    % duration of the robot's move back home

% launcher (a stiff spring-damper that positions and releases the ball)
launch_k = 5000;       % N/m
launch_c = 55;         % N/(m/s), about critical damping for the 149 g ball
