% Read the full true trajectory and the UKF position estimate
truth = out.truePosition;
T = reshape(truth.Data, [], numel(truth.Time)).';

estPos = squeeze(out.estimatedPosition.Data);
if size(estPos, 1) == 3
    estPos = estPos.';
end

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

% Convert future offsets to simulation times and interpolate truth
targetTimes = tNow + timeAhead;
trueFuture = interp1(truth.Time(:), T, targetTimes, 'linear');

% Display the complete trajectory plus the highlighted 0.30 s forecast
figure;

plot3(T(:,1), T(:,2), T(:,3), ...
    'r--', 'LineWidth', 1.8);
hold on;

plot3(estPos(:,1), estPos(:,2), estPos(:,3), ...
    'b-', 'LineWidth', 1.1);

scatter3(positions(1,:), ...
    positions(2,:), ...
    positions(3,:), ...
    45, timeAhead, 'filled');

plot3(positions(1,:), ...
    positions(2,:), ...
    positions(3,:), 'k-', 'LineWidth', 1.2);

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

title(sprintf('Complete Ball Trajectory & 0.30 s Forecast at t = %.2f s', tNow));

cb = colorbar;
cb.Label.String = 'Time ahead (s)';

grid on;
view(3);

% Rescale axes to fit the complete trajectory with padding
allX = [T(:,1).', estPos(:,1).', positions(1,:)];
allY = [T(:,2).', estPos(:,2).', positions(2,:)];
allZ = [T(:,3).', estPos(:,3).', positions(3,:)];

minSpan = 0.5; % metres
padFrac = 0.1;

xSpan = max(max(allX) - min(allX), minSpan);
ySpan = max(max(allY) - min(allY), minSpan);
zSpan = max(max(allZ) - min(allZ), minSpan);

xMid = 0.5 * (max(allX) + min(allX));
yMid = 0.5 * (max(allY) + min(allY));
zMid = 0.5 * (max(allZ) + min(allZ));

xlim([xMid - (0.5 + padFrac)*xSpan, xMid + (0.5 + padFrac)*xSpan]);
ylim([yMid - (0.5 + padFrac)*ySpan, yMid + (0.5 + padFrac)*ySpan]);
zlim([max(0, zMid - (0.5 + padFrac)*zSpan), zMid + (0.5 + padFrac)*zSpan]);
pbaspect([1.5 1 1]);

lgd = legend('Complete true trajectory', ...
    'Complete UKF trajectory', ...
    'Predicted points (0.30 s)', ...
    'Predicted path (0.30 s)', ...
    'Location', 'best');
lgd.Title.String = 'Click item to hide/show';
lgd.ItemHitFcn = @togglePlotVisibility;

% Compare the final predicted and true positions for the 0.30 s forecast
disp('Final point: predicted versus true, in metres');

disp(table(positions(:,end), trueFuture(end,:).', ...
    'VariableNames', {'Predicted_m', 'True_m'}, ...
    'RowNames', {'X','Y','Z'}));

function togglePlotVisibility(~, event)
    if strcmp(event.Peer.Visible, 'on')
        event.Peer.Visible = 'off';
    else
        event.Peer.Visible = 'on';
    end
end
