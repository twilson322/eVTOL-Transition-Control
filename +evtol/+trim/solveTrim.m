function trim = solveTrim(airspeed, pitch, tilt, p, disabledRotors)
%SOLVETRIM Least-squares level-flight trim at a given airspeed, pitch and tilt within actuator limits.
%   trim.isFeasible is true when the weighted force and moment residual is below p.trim.residualTolerance.
%   A small bank angle (up to p.trim.bankLimit_rad) may cancel a net sideways rotor force. Its effect on
%   the vertical gravity component is neglected, which is below 0.4 percent at 5 degrees.
if nargin < 5
    disabledRotors = false(1, p.derived.rotorCount);
end
rotorCount = p.derived.rotorCount;
weight = p.vehicle.mass_kg * p.environment.gravity_mps2;
rowScale = diag(1 ./ [weight * ones(3, 1); weight * ones(3, 1)]);
effectorScale = [p.rotors.thrustCoefficient_Npradps2 * p.rotors.speedMaximum_radps(:).^2; p.surfaces.deflectionLimit_rad(:); 1];
regularization = sqrt(p.trim.regularizationWeight) * diag(1 ./ effectorScale);
bankSineLimit = sin(p.trim.bankLimit_rad);
lateralGravityColumn = [0; weight * cos(pitch); 0; 0; 0; 0];

rotorSpeedGuess = zeros(1, rotorCount);
solution = [];
for refinement = 1:3
    [effectiveness, passiveLoads, lowerBound, upperBound] = evtol.trim.equilibriumLinearSystem(airspeed, pitch, tilt, rotorSpeedGuess, p);
    lowerBound([disabledRotors, false(1, 3)]) = 0;
    upperBound([disabledRotors, false(1, 3)]) = 0;
    effectiveness = [effectiveness, lateralGravityColumn];
    lowerBound = [lowerBound; -bankSineLimit];
    upperBound = [upperBound; bankSineLimit];
    stackedMatrix = [rowScale * effectiveness; regularization];
    stackedTarget = [-rowScale * passiveLoads; zeros(rotorCount + 4, 1)];
    solution = evtol.control.solveBoundedLeastSquares(stackedMatrix, stackedTarget, lowerBound, upperBound, solution);
    axialAirspeed = (airspeed * [cos(pitch); 0; sin(pitch)])' * evtol.model.rotorAxes(tilt, p);
    rotorSpeedGuess = evtol.model.rotorSpeedForThrust(solution(1:rotorCount) ./ p.rotors.thrustScale(:), axialAirspeed, p);
end

residual = rowScale * (effectiveness * solution + passiveLoads);
thrust = solution(1:rotorCount)';
axialAirspeed = (airspeed * [cos(pitch); 0; sin(pitch)])' * evtol.model.rotorAxes(tilt, p);
inducedSpeed = -axialAirspeed / 2 + sqrt((axialAirspeed / 2).^2 + thrust / (2 * p.environment.airDensity_kgpm3 * p.derived.diskArea_m2));

trim.airspeed_mps = airspeed;
trim.pitch_rad = pitch;
trim.tilt_rad = tilt;
trim.thrust_N = thrust;
trim.rotorSpeed_radps = rotorSpeedGuess;
trim.surface_rad = solution(rotorCount + (1:3))';
trim.bank_rad = asin(solution(end));
trim.residualNorm = norm(residual);
trim.isFeasible = trim.residualNorm < p.trim.residualTolerance;
trim.inducedPower_W = sum(thrust .* (max(axialAirspeed, 0) + inducedSpeed));
end
