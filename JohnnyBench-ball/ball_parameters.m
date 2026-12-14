ball_raduis=3.75;%cm
ball_mass=149;%g
% Virtual gripper (holds the ball on the robot tip once caught)
grip_radius = ball_raduis/100;   % m, gripper closes when ball centre is this close to the tip
grip_k      = 1500;              % N/m, holding stiffness
grip_c      = 20;                % N/(m/s), holding damping
grip_Fmax   = 100;               % N, force limit
