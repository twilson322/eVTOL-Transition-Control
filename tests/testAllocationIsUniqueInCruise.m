function testAllocationIsUniqueInCruise()
%In cruise the rudder and differential tilting-rotor thrust can cancel each other in yaw. The
%allocation must still return one command whatever the solver's starting point, or the command hops
%between equivalent effector mixes from one step to the next. This reproduces the lateral limit
%cycle that the effector-change weight removed.
parameters = evtol.deriveParameters(evtol.defaultParameters());
pitch = deg2rad(3.8);
velocityAirBody = 26 * [cos(pitch); 0; sin(pitch)];
tilt = pi / 2;
axialAirspeed = velocityAirBody' * evtol.model.rotorAxes(tilt, parameters);
rotorSpeed = evtol.model.rotorSpeedForThrust([0, 0, 0, 0, 23, 23], axialAirspeed, parameters);
effectiveness = evtol.control.controlEffectiveness(velocityAirBody, tilt, rotorSpeed, ...
    false(1, parameters.derived.rotorCount), parameters);

[thrustMinimum, thrustMaximum] = evtol.trim.thrustLimits(axialAirspeed, parameters);
lowerBound = [thrustMinimum(:); -parameters.surfaces.deflectionLimit_rad(:)];
upperBound = [thrustMaximum(:); parameters.surfaces.deflectionLimit_rad(:)];
effectorReference = [0; 0; 0; 0; 23; 23; 0; deg2rad(-9); 0];
preferenceWeights = [1 ./ ...
    (parameters.rotors.thrustCoefficient_Npradps2 * parameters.rotors.speedMaximum_radps.^2), ...
    1 ./ parameters.surfaces.deflectionLimit_rad]';
effectorRange = upperBound - lowerBound;

rng(11);
for trial = 1:50
    demand = [0.5; 0.5; 2; 2; 2] .* randn(5, 1);
    nearStart = zeros(9, 1);
    farStart = (rand(9, 1) - 0.5) .* effectorRange;
    fromNear = evtol.control.allocateEffectors(effectiveness, demand, effectorReference, ...
        lowerBound, upperBound, ...
        zeros(9, 1), preferenceWeights, nearStart, parameters);
    fromFar = evtol.control.allocateEffectors(effectiveness, demand, effectorReference, ...
        lowerBound, upperBound, ...
        zeros(9, 1), preferenceWeights, farStart, parameters);
    normalizedDifference = max(abs(fromNear - fromFar) ./ effectorRange);
    assert(normalizedDifference < 1e-4, ...
        'allocation depends on the starting point (trial %d, %.2g of range)', trial, ...
        normalizedDifference);
end
end
