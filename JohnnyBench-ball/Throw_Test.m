% Run all throws of throw_sequence.m one after another in a single simulation,
% then show which ones the robot caught. Edit the list in throw_sequence.m to change the throws.
clear;
ball_parameters; robot_parameters; load robot_tree.mat; throw_sequence

out = sim('ball_simulation');

Catch_Error                                   % per-throw table

% ---- picture: each throw's flight, and the tip path ----
ballXYZ = reshape(out.truePosition.Data, [], numel(out.truePosition.Time)).';
tBall   = out.truePosition.Time(:);
tipXYZ  = reshape(out.tipPosition.Data, [], numel(out.tipPosition.Time)).';
tTip    = out.tipPosition.Time(:);

figure('Name', 'Throw sequence');
hold on; grid on; axis equal; view(40, 20);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
plot3(tipXYZ(:,1), tipXYZ(:,2), tipXYZ(:,3), 'k-', 'LineWidth', 1);
for k = 1:size(throw_v, 1)
    tRelease = (k-1)*T_cycle + T_reposition + T_runup;
    if caught(k)
        tEnd = tRelease + tCatch(k); c = [0.1 0.5 0.9];
    else
        tEnd = k*T_cycle;            c = [0.85 0.2 0.2];
    end
    w = tBall >= tRelease & tBall <= tEnd;
    plot3(ballXYZ(w,1), ballXYZ(w,2), ballXYZ(w,3), '-', 'Color', c, 'LineWidth', 1.2);
    if caught(k)
        j = find(w, 1, 'last');
        plot3(ballXYZ(j,1), ballXYZ(j,2), ballXYZ(j,3), 'o', 'Color', c, 'MarkerFaceColor', c);
    end
end
title(sprintf('%d throws in one run: blue = caught, red = missed, black = robot tip', size(throw_v,1)));

% ---- timeline: distance between ball and tip over the whole run ----
figure('Name', 'Throw sequence timeline');
d = vecnorm(interp1(tBall, ballXYZ, tTip) - tipXYZ, 2, 2);
plot(tTip, 1000*d, 'k-'); hold on; grid on;
plot(out.grasped.Time, 200*double(out.grasped.Data(:)), 'b-', 'LineWidth', 1.5);
for k = 1:size(throw_v, 1)
    xline((k-1)*T_cycle + T_reposition + T_runup, ':', throw_names(k), 'LabelOrientation', 'aligned', 'FontSize', 7);
end
ylim([0 600]); xlabel('time (s)'); ylabel('ball-to-tip distance (mm)');
legend('ball-to-tip distance', 'gripper closed (scaled)', 'Location', 'northeast');
title('Release of each throw (dotted lines) and catches over the whole run');
