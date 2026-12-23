function testControlEffectivenessMatchesPlant()
%The controller's effectiveness matrix must match finite differences of the full plant model.
parameters = evtol.deriveParameters(evtol.defaultParameters());
index = parameters.derived.stateIndex;
cases = [0, 0, 0; 12, deg2rad(40), deg2rad(8); 26, pi/2, deg2rad(3)];
for caseIndex = 1:size(cases, 1)
    airspeed = cases(caseIndex, 1);
    tilt = cases(caseIndex, 2);
    pitch = cases(caseIndex, 3);
    state = zeros(parameters.derived.stateCount, 1);
    state(index.quaternion) = evtol.math.eulerToQuaternion(0, pitch, 0);
    state(index.velocity) = [airspeed; 0; 0];
    state(index.rotorSpeed) = 400;
    state(index.tilt) = tilt;
    command.rotorSpeed_radps = 400 * ones(1, parameters.derived.rotorCount);
    command.surface_rad = zeros(1, 3);
    command.tilt_rad = tilt;

    rotationBodyToWorld = evtol.math.quaternionToRotationMatrix(state(index.quaternion));
    velocityAirBody = rotationBodyToWorld' * state(index.velocity);
    effectiveness = evtol.control.controlEffectiveness(velocityAirBody, tilt, ...
        state(index.rotorSpeed), false(1, parameters.derived.rotorCount), parameters);
    baseline = plantPseudoControl(state, command, parameters);
    axialAirspeed = velocityAirBody' * evtol.model.rotorAxes(tilt, parameters);

    for rotorIndex = 1:parameters.derived.rotorCount
        perturbed = state;
        thrustNow = evtol.model.rotorThrust(state(index.rotorSpeed), axialAirspeed, parameters);
        targetThrust = thrustNow;
        targetThrust(rotorIndex) = targetThrust(rotorIndex) + 0.5;
        perturbed(index.rotorSpeed) = evtol.model.rotorSpeedForThrust(targetThrust, ...
            axialAirspeed, parameters);
        numerical = (plantPseudoControl(perturbed, command, parameters) - baseline) / 0.5;
        assert(norm(numerical - effectiveness(:, rotorIndex)) < 0.01 * ...
            norm(effectiveness(:, rotorIndex)) + 1e-4, ...
            'rotor %d effectiveness mismatch at case %d', rotorIndex, caseIndex);
    end
    for surfaceIndex = 1:3
        perturbed = state;
        perturbed(index.surface(surfaceIndex)) = 1e-3;
        numerical = (plantPseudoControl(perturbed, command, parameters) - baseline) / 1e-3;
        column = effectiveness(:, parameters.derived.rotorCount + surfaceIndex);
        assert(norm(numerical - column) < 0.02 * norm(column) + 1e-6, ...
            'surface %d effectiveness mismatch at case %d', surfaceIndex, caseIndex);
    end
end
end

function pseudoControl = plantPseudoControl(state, command, parameters)
[stateRate, specificForce] = evtol.model.stateDerivative(state, command, zeros(3, 1), parameters);
pseudoControl = [specificForce([1, 3]); stateRate(parameters.derived.stateIndex.bodyRate)];
end
