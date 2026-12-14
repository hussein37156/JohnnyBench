% Read the recorded signals
meas = out.measError;
ukf  = out.ukfError;

% Put time samples in rows and X, Y, Z in columns
measurementError = reshape( ...
    meas.Data, [], numel(meas.Time)).';

filterError = reshape( ...
    ukf.Data, [], numel(ukf.Time)).';

% Use only free flight of every throw (after release, before the gripper closes)
measurementError = measurementError(free_flight(meas.Time, out, T_cycle, T_reposition, T_runup), :);
filterError = filterError(free_flight(ukf.Time, out, T_cycle, T_reposition, T_runup), :);

% Check that each signal contains three axes
assert(size(measurementError,2) == 3, ...
    'Measurement error must contain X, Y, Z.');

assert(size(filterError,2) == 3, ...
    'UKF error must contain X, Y, Z.');

% Calculate RMSE in millimetres
rmseMeasurement = 1000*sqrt(mean(measurementError.^2, 1));
rmseUKF = 1000*sqrt(mean(filterError.^2, 1));

% Display results
results = table( ...
    rmseMeasurement(:), rmseUKF(:), ...
    'VariableNames', {'Measurement_RMSE_mm', 'UKF_RMSE_mm'}, ...
    'RowNames', {'X', 'Y', 'Z'});

disp(results)