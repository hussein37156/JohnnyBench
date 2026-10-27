% Read prediction and true position
pred = out.predictedPosition;
truth = out.truePosition;

% Arrange data: rows = time samples, columns = X, Y, Z
P = reshape(pred.Data, [], numel(pred.Time)).';
T = reshape(truth.Data, [], numel(truth.Time)).';

% Check the recorded signals
assert(size(P,2) == 3 && size(T,2) == 3, ...
    'Each signal must contain X, Y, Z.');

dt = 0.01;
tau = 0.1;

assert(all(abs(diff(pred.Time) - dt) < 1e-8), ...
    'Sample time must be 0.01 seconds.');

assert(numel(pred.Time) == numel(truth.Time) && ...
    all(abs(pred.Time(:) - truth.Time(:)) < 1e-8), ...
    'The two signals must have matching time samples.');

% Prediction horizon: 0.1 seconds = 10 samples
shift = round(tau/dt);

assert(size(P,1) > shift, ...
    'Not enough recorded samples.');

% Compare prediction at t with truth at t + 0.1 seconds
predictionError = P(1:end-shift,:) - T(1+shift:end,:);

% Calculate RMSE in millimetres
predictionRMSE = 1000*sqrt(mean(predictionError.^2, 1));

% Display results
results = table(predictionRMSE(:), ...
    'VariableNames', {'Prediction_RMSE_mm'}, ...
    'RowNames', {'X', 'Y', 'Z'});

disp(results)
% Times when predictions were made
predictionTimes = pred.Time(1:end-shift);
predictionTimes = predictionTimes(:);

% Evaluate predictions made from 0.15 seconds onward
keep = predictionTimes >= 0.15;

assert(any(keep), 'No samples remain after 0.15 seconds.');

% RMSE after the initial period, in millimetres
rmseAfterStart = 1000*sqrt( ...
    mean(predictionError(keep,:).^2, 1));

comparison = table( ...
    predictionRMSE(:), rmseAfterStart(:), ...
    'VariableNames', {'Full_Run_mm', 'After_015s_mm'}, ...
    'RowNames', {'X', 'Y', 'Z'});

disp(comparison)