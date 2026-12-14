initial_config=[0 0 0 -pi/2 0 pi/2 0]; 
initial_pose=[0.553444825661747 0.001328725568027 0.623288667002045];
R=[6.28 6.28 6.28 6.28 29.3 29.3 29.3];
K=[0.1883 0.1882 0.1883 0.1883 0.1528 0.1528 0.1528];
B=diag(K./R);
D=diag(K.*K./R);
ts_trajectory=0.04;
ts_encoder=0.01;
ts_controller=0.01;
tip_transformation=[1 0 0 0;
                    0 1 0 0;
                    0 0 1 0.05665;
                    0 0 0 1];
Kd=30*ones(1,7);   % V/(rad/s), joint velocity feedback gain (uses the Kalman filter velocity estimate)
