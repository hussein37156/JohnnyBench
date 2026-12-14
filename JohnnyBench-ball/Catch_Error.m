% Catch result of every throw in the run (run after the simulation and throw_sequence)
ball = out.truePosition;
tip  = out.tipPosition;
g    = out.grasped;

ballXYZ = reshape(ball.Data, [], numel(ball.Time)).';
tipXYZ  = reshape(tip.Data,  [], numel(tip.Time)).';
tTip    = tip.Time(:);
ballXYZ = interp1(ball.Time(:), ballXYZ, tTip, 'linear');
distance = vecnorm(ballXYZ - tipXYZ, 2, 2);
grasp = interp1(g.Time(:), double(g.Data(:)), tTip, 'previous', 'extrap') > 0.5;

nThrows = size(throw_v, 1);
caught = false(nThrows,1); tCatch = nan(nThrows,1); dCatch = nan(nThrows,1);
holdMax = nan(nThrows,1); closest = nan(nThrows,1);
for k = 1:nThrows
    tRelease = (k-1)*T_cycle + T_reposition + T_runup;
    w = tTip >= tRelease & tTip < k*T_cycle;          % this throw's flight window
    closest(k) = min(distance(w));
    i = find(w & grasp, 1);
    if ~isempty(i)
        caught(k)  = true;
        tCatch(k)  = tTip(i) - tRelease;                % time after release
        dCatch(k)  = distance(i);
        h = w & tTip >= tTip(i) + 0.1;
        if any(h), holdMax(k) = max(distance(h)); end
    end
end

results = table(throw_names(:), throw_v, caught, round(tCatch,2), round(1000*dCatch,1), ...
    round(1000*holdMax,1), round(1000*closest,1), ...
    'VariableNames', {'Throw','Velocity_mps','Caught','Catch_after_release_s', ...
                      'Catch_error_mm','Hold_error_max_mm','Closest_mm'});
disp(results)
fprintf('Caught %d of %d throws\n', nnz(caught), nThrows);
