% Read the predicted trajectories
future = out.futurePositions;
futureTimes = out.futureTimes;

% Select the prediction made closest to 0.2 seconds
[~, idx] = min(abs(future.Time - 0.2));
tNow = future.Time(idx);

% Each recorded sample contains a 3-by-30 trajectory
allPositions = reshape(future.Data, 3, 30, []);
positions = allPositions(:,:,idx);

% Read the corresponding future time offsets
allTimes = reshape(futureTimes.Data, 30, []);
timeAhead = allTimes(:,idx);

% Display the predicted trajectory
figure;

scatter3(positions(1,:), ...
    positions(2,:), ...
    positions(3,:), ...
    45, timeAhead, 'filled');

hold on;

plot3(positions(1,:), ...
    positions(2,:), ...
    positions(3,:), 'k-');

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

title(sprintf('Future trajectory predicted at t = %.2f s', tNow));

cb = colorbar;
cb.Label.String = 'Time ahead (s)';

grid on;
axis equal;
view(3);
% Read the true position
truth = out.truePosition;

T = reshape(truth.Data, [], numel(truth.Time)).';

% Convert future offsets to simulation times
targetTimes = tNow + timeAhead;

% Get the true positions at the corresponding future times
trueFuture = interp1( ...
    truth.Time(:), T, targetTimes, 'linear');

% Add the true trajectory to the existing figure
hold on;

plot3(trueFuture(:,1), ...
    trueFuture(:,2), ...
    trueFuture(:,3), ...
    'r--', 'LineWidth', 2);

legend('Predicted points', ...
    'Predicted path', ...
    'True future path', ...
    'Location', 'best');

% Compare the final predicted and true positions
disp('Final point: predicted versus true, in metres');

disp(table(positions(:,end), trueFuture(end,:).', ...
    'VariableNames', {'Predicted_m', 'True_m'}, ...
    'RowNames', {'X','Y','Z'}));