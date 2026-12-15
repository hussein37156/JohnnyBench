function sNext = propagateBallHybrid(s, dtTotal)
%PROPAGATEBALLHYBRID Event-driven hybrid ballistic propagation with ground restitution.
%   sNext = propagateBallHybrid(s, dtTotal) propagates the 6-element state
%   s = [x; y; z; vx; vy; vz] forward by dtTotal seconds under gravity,
%   resolving exact sub-step ground contact and restitution at z = zFloor.

% Physical parameters matching ball_simulation.slx
g = 9.80665;        % Gravity acceleration (m/s^2)
zFloor = 0.0375;    % Ball center height at ground contact (ball_raduis = 3.75 cm)
e = 0.80;           % Effective normal coefficient of restitution
vRest = 0.05;       % Vertical speed threshold for resting/rolling mode (m/s)
zTol = 1e-4;        % Height tolerance for ground contact (m)

x  = s(1);
y  = s(2);
z  = s(3);
vx = s(4);
vy = s(5);
vz = s(6);

% Handle sigma points that start below the ground plane
if z < zFloor
    if vz < 0
        % Mirror penetration smoothly across the guard surface
        z = zFloor + e * (zFloor - z);
        vz = -e * vz;
        if vz < vRest
            z = zFloor;
            vz = 0;
        end
    else
        z = zFloor;
        if vz < vRest
            vz = 0;
        end
    end
end

tRem = dtTotal;
maxEvents = 20;

for iter = 1:maxEvents
    if tRem <= 0
        break;
    end

    % Resting / rolling on the ground: normal force balances gravity
    if (z <= zFloor + zTol) && (vz <= vRest)
        x = x + vx * tRem;
        y = y + vy * tRem;
        z = zFloor;
        vz = 0;
        tRem = 0;
        break;
    end

    % Free-flight phase: solve z + vz*t - 0.5*g*t^2 = zFloor for tHit > 0
    dz = max(z - zFloor, 0);
    disc = vz * vz + 2 * g * dz;
    sqrtDisc = sqrt(max(disc, 0));
    tHit = (vz + sqrtDisc) / g;

    if tHit >= tRem
        % No impact within remaining time
        x  = x + vx * tRem;
        y  = y + vy * tRem;
        z  = z + vz * tRem - 0.5 * g * tRem * tRem;
        vz = vz - g * tRem;
        if z < zFloor
            z = zFloor;
        end
        tRem = 0;
        break;
    else
        % Advance to exact impact instant
        x = x + vx * tHit;
        y = y + vy * tHit;
        z = zFloor;
        vzImpact = -sqrtDisc;

        % Apply restitution reset map
        vz = -e * vzImpact;
        tRem = tRem - tHit;

        % Transition to resting/rolling mode if rebound is below threshold
        if vz <= vRest
            x = x + vx * tRem;
            y = y + vy * tRem;
            z = zFloor;
            vz = 0;
            tRem = 0;
            break;
        end
    end
end

sNext = [x; y; z; vx; vy; vz];

end
