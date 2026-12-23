function maximumYawAcceleration = hoverYawAuthority(parameters, disabledRotors)
%HOVERYAWAUTHORITY Largest yaw angular acceleration (rad/s^2) the rotors can add in hover while
%   holding vertical force and roll and pitch moments at trim. Found by bisection on the bounded
%   least-squares allocation, so rotor thrust limits are respected exactly.
if nargin < 2
    disabledRotors = false(1, parameters.derived.rotorCount);
end
maximumYawAcceleration = 0;
hover = evtol.trim.solveTrim(0, 0, 0, parameters, disabledRotors);
if ~hover.isFeasible
    return
end
rotorCount = parameters.derived.rotorCount;
effectiveness = evtol.control.controlEffectiveness(zeros(3, 1), 0, hover.rotorSpeed_radps(:)', ...
    disabledRotors, parameters);
heldRowsAndYaw = effectiveness(2:5, 1:rotorCount);
[~, thrustMaximum] = evtol.trim.thrustLimits(zeros(1, rotorCount), parameters);
lowerIncrement = -hover.thrust_N(:);
upperIncrement = thrustMaximum(:) - hover.thrust_N(:);
lowerIncrement(disabledRotors) = 0;
upperIncrement(disabledRotors) = 0;

% The 4 held rows leave the 6 rotor increments underdetermined, and the solver needs full column
% rank, so a tiny Tikhonov block is stacked underneath. Its pull on the held rows is ~1e-7 of the
% target, far below the feasibility tolerance.
regularization = sqrt(1e-8) * eye(rotorCount);
stackedMatrix = [heldRowsAndYaw; regularization];
tolerance = 1e-4;
low = 0;
high = 50;
for iteration = 1:30
    candidate = (low + high) / 2;
    target = [0; 0; 0; candidate];
    increment = evtol.control.solveBoundedLeastSquares(stackedMatrix, ...
        [target; zeros(rotorCount, 1)], ...
        lowerIncrement, upperIncrement, zeros(rotorCount, 1), 50);
    if norm(heldRowsAndYaw * increment - target) < tolerance
        low = candidate;
    else
        high = candidate;
    end
end
maximumYawAcceleration = low;
end
