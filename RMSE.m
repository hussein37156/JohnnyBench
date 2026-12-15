% Compare the UKF position estimate with the true ball position.
truth = out.truePosition;
estimate = out.estimatedPosition;

T = positionSamples(truth);
E = positionSamples(estimate);

assert(isequal(size(T), size(E)), ...
    'True and estimated positions must have the same number of samples.');

assert(size(T, 2) == 3, ...
    'Each position must contain X, Y, Z.');

% RMSE in millimetres
positionError = E - T;
rmseUKF = 1000 * sqrt(mean(positionError.^2, 1));

results = table(rmseUKF(:), ...
    'VariableNames', {'UKF_RMSE_mm'}, ...
    'RowNames', {'X', 'Y', 'Z'});

disp(results)

function samples = positionSamples(signal)
%POSITIONSAMPLES Return position samples as rows, with X, Y, Z in columns.
samples = squeeze(signal.Data);
if size(samples, 1) == 3
    samples = reshape(samples, 3, []).';
end
end
