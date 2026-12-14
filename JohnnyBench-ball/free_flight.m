function [inFlight, throwIndex] = free_flight(t, out, T_cycle, T_reposition, T_runup)
% Logical mask of the samples t where the ball flies freely: after release, before the gripper
% closes and before the ball first touches the ground. Also returns the throw each sample belongs to.
t = t(:);
throwIndex = floor(t/T_cycle + 1e-9) + 1;
tRelease = (throwIndex - 1)*T_cycle + T_reposition + T_runup;
afterRelease = t >= tRelease - 1e-9;

g = out.grasped;
held = interp1(g.Time(:), double(g.Data(:)), t, 'previous', 'extrap') > 0.5;

% first bounce of each throw: the ball stops falling and starts rising again
% (the contact lasts only a few ms, so it is found from the motion, not from the height)
ball = out.truePosition;
z = reshape(ball.Data, [], numel(ball.Time)).'; z = z(:,3); tb = ball.Time(:);
rising = [false; diff(z) > 0];
bounce = rising & [false; ~rising(1:end-1)];     % falling -> rising
landed = false(size(t));
for k = unique(throwIndex(afterRelease)).'
    r = (k - 1)*T_cycle + T_reposition + T_runup;
    hit = tb(find(tb >= r & tb < k*T_cycle & bounce, 1));
    if ~isempty(hit)
        landed = landed | (throwIndex == k & t >= hit - 0.015);   % include the sample of the impact
    end
end

inFlight = afterRelease & ~held & ~landed;
end
