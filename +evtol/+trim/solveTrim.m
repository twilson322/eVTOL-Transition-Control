function trim = solveTrim(airspeed, pitch, tilt, parameters, disabledRotors)
%SOLVETRIM Least-squares level-flight trim at a given airspeed, pitch and tilt within actuator
%   limits. trim.isFeasible is true when the weighted force and moment residual is below
%   parameters.trim.residualTolerance. A small bank angle (up to parameters.trim.bankLimit_rad) may
%   cancel a net sideways rotor force. Its effect on the vertical gravity component is neglected,
%   which is below 0.4 percent at 5 degrees.
if nargin < 5
    disabledRotors = false(1, parameters.derived.rotorCount);
end
rotorCount = parameters.derived.rotorCount;
weight = parameters.vehicle.mass_kg * parameters.environment.gravity_mps2;
rowScale = diag(1 ./ [weight * ones(3, 1); weight * ones(3, 1)]);
effectorScale = [parameters.rotors.thrustCoefficient_Npradps2 * ...
    parameters.rotors.speedMaximum_radps(:).^2;
    parameters.surfaces.deflectionLimit_rad(:);
    1];
regularization = sqrt(parameters.trim.regularizationWeight) * diag(1 ./ effectorScale);
bankSineLimit = sin(parameters.trim.bankLimit_rad);
lateralGravityColumn = [0; weight * cos(pitch); 0; 0; 0; 0];

rotorSpeedGuess = zeros(1, rotorCount);
solution = [];
for refinement = 1:3
    [effectiveness, passiveLoads, lowerBound, ...
        upperBound] = evtol.trim.equilibriumLinearSystem(airspeed, pitch, tilt, rotorSpeedGuess, ...
        parameters);
    lowerBound([disabledRotors, false(1, 3)]) = 0;
    upperBound([disabledRotors, false(1, 3)]) = 0;
    effectiveness = [effectiveness, lateralGravityColumn];
    lowerBound = [lowerBound; -bankSineLimit];
    upperBound = [upperBound; bankSineLimit];
    stackedMatrix = [rowScale * effectiveness; regularization];
    stackedTarget = [-rowScale * passiveLoads; zeros(rotorCount + 4, 1)];
    solution = evtol.control.solveBoundedLeastSquares(stackedMatrix, stackedTarget, lowerBound, ...
        upperBound, solution);
    axialAirspeed = (airspeed * [cos(pitch);
        0;
        sin(pitch)])' * evtol.model.rotorAxes(tilt, parameters);
    rotorSpeedGuess = evtol.model.rotorSpeedForThrust(solution(1:rotorCount) ./ ...
        parameters.rotors.thrustScale(:), axialAirspeed, parameters);
end

residual = rowScale * (effectiveness * solution + passiveLoads);
thrust = solution(1:rotorCount)';
axialAirspeed = (airspeed * [cos(pitch); 0; sin(pitch)])' * evtol.model.rotorAxes(tilt, parameters);
inducedSpeed = -axialAirspeed / 2 + ...
    sqrt((axialAirspeed / 2).^2 + ...
    thrust / (2 * parameters.environment.airDensity_kgpm3 * parameters.derived.diskArea_m2));

trim.airspeed_mps = airspeed;
trim.pitch_rad = pitch;
trim.tilt_rad = tilt;
trim.thrust_N = thrust;
trim.rotorSpeed_radps = rotorSpeedGuess;
trim.surface_rad = solution(rotorCount + (1:3))';
trim.bank_rad = asin(solution(end));
trim.residualNorm = norm(residual);
trim.isFeasible = trim.residualNorm < parameters.trim.residualTolerance;
trim.inducedPower_W = sum(thrust .* (max(axialAirspeed, 0) + inducedSpeed));
end
