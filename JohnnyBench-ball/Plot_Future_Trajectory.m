% Read the predicted trajectories
future = out.futurePositions;
futureTimes = out.futureTimes;

% Number of predicted points per sample (taken from the data, not hard-coded)
N = numel(futureTimes.Data) / numel(futureTimes.Time);

% Select the prediction made 0.2 seconds after the release of the first throw
[~, idx] = min(abs(future.Time - (T_reposition + T_runup + 0.2)));
tNow = future.Time(idx);

% Each recorded sample contains a 3-by-N trajectory
allPositions = reshape(future.Data, 3, N, []);
positions = allPositions(:,:,idx);

% Read the corresponding future time offsets
allTimes = reshape(futureTimes.Data, N, []);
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

% Only compare with free flight of this throw: stop at the catch or at the end of the cycle
tEnd = T_cycle;
k = find(out.grasped.Data(:) > 0.5 & out.grasped.Time(:) > tNow, 1);
if ~isempty(k) && out.grasped.Time(k) < tEnd
    tEnd = out.grasped.Time(k);
end

% Convert future offsets to simulation times, within free flight
targetTimes = tNow + timeAhead;
inFlight = targetTimes <= tEnd;

% Get the true positions at the corresponding future times
trueFuture = interp1(truth.Time(:), T, targetTimes(inFlight), 'linear');

% Add the true trajectory to the existing figure
plot3(trueFuture(:,1), ...
    trueFuture(:,2), ...
    trueFuture(:,3), ...
    'r--', 'LineWidth', 2);

legend('Predicted points', ...
    'Predicted path', ...
    'True future path', ...
    'Location', 'best');

% Compare the last predicted point that can be checked against the truth
last = find(inFlight, 1, 'last');
fprintf('Last checked point: %.2f s ahead (t = %.2f s), in metres\n', ...
    timeAhead(last), targetTimes(last));

disp(table(positions(:,last), trueFuture(end,:).', ...
    'VariableNames', {'Predicted_m', 'True_m'}, ...
    'RowNames', {'X','Y','Z'}));
