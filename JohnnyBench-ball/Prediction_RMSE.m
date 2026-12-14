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

% Use only free flight: prediction made in flight, and the truth 0.1 s later still in the same flight
[flyNow, throwNow]   = free_flight(pred.Time(1:end-shift), out, T_cycle, T_reposition, T_runup);
[flyLater, throwLater] = free_flight(pred.Time(1+shift:end), out, T_cycle, T_reposition, T_runup);
inFlight = flyNow & flyLater & throwNow == throwLater;
predictionError = predictionError(inFlight, :);

% Calculate RMSE in millimetres
predictionRMSE = 1000*sqrt(mean(predictionError.^2, 1));

% Display results
results = table(predictionRMSE(:), ...
    'VariableNames', {'Prediction_RMSE_mm'}, ...
    'RowNames', {'X', 'Y', 'Z'});

disp(results)
% Times when predictions were made
predictionTimes = pred.Time(1:end-shift);
predictionTimes = predictionTimes(inFlight(:));

% Evaluate predictions made from 0.15 seconds after each release onward
throwOfPrediction = floor(predictionTimes/T_cycle + 1e-9);
timeSinceRelease = predictionTimes - throwOfPrediction*T_cycle - (T_reposition + T_runup);
keep = timeSinceRelease >= 0.15;

assert(any(keep), 'No samples remain 0.15 seconds after release.');

% RMSE after the initial period, in millimetres
rmseAfterStart = 1000*sqrt( ...
    mean(predictionError(keep,:).^2, 1));

comparison = table( ...
    predictionRMSE(:), rmseAfterStart(:), ...
    'VariableNames', {'All_flight_mm', 'From_015s_after_release_mm'}, ...
    'RowNames', {'X', 'Y', 'Z'});

disp(comparison)