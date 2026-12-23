function validateParameters(parameters)
%VALIDATEPARAMETERS Rejects physically meaningless parameter sets with a named error.

requirePositive(parameters.vehicle.mass_kg, 'vehicle.mass_kg');
requirePositive(parameters.environment.airDensity_kgpm3, 'environment.airDensity_kgpm3');
requirePositive(parameters.wing.area_m2, 'wing.area_m2');
requirePositive(parameters.wing.span_m, 'wing.span_m');
requirePositive(parameters.wing.meanChord_m, 'wing.meanChord_m');
requirePositive(parameters.rotors.thrustCoefficient_Npradps2, 'rotors.thrustCoefficient_Npradps2');
requirePositive(parameters.rotors.motorTimeConstant_s, 'rotors.motorTimeConstant_s');
requirePositive(parameters.control.innerLoopRate_Hz, 'control.innerLoopRate_Hz');
requirePositive(parameters.control.outerLoopRate_Hz, 'control.outerLoopRate_Hz');
requirePositive(parameters.sensors.attitudeErrorCorrelationTime_s, ...
    'sensors.attitudeErrorCorrelationTime_s');
requirePositive(parameters.control.yawNaturalFrequency_radps, 'control.yawNaturalFrequency_radps');
requirePositive(parameters.control.effectorChangeWeight, 'control.effectorChangeWeight');
requirePositive(parameters.control.abortDeceleration_mps2, 'control.abortDeceleration_mps2');
requirePositive(parameters.control.forwardCapacityPitchFadeDynamicPressure_Pa, ...
    'control.forwardCapacityPitchFadeDynamicPressure_Pa');

inertia = parameters.vehicle.inertia_kgm2;
if ~isequal(size(inertia), [3, 3]) || norm(inertia - inertia', 'fro') > 1e-12 || ...
    min(eig(inertia)) <= 0
    error('evtol:invalidInertia', ...
        'vehicle.inertia_kgm2 must be a symmetric positive definite 3x3 matrix.');
end

rotorCount = size(parameters.rotors.positionBody_m, 2);
if size(parameters.rotors.positionBody_m, 1) ~= 3
    error('evtol:invalidRotorTable', 'rotors.positionBody_m must have 3 rows (x, y, z).');
end
rotorFields = {'isTilting', 'spinDirection', 'speedMinimum_radps', 'speedMaximum_radps', ...
    'thrustScale', 'cantAngle_rad'};
for rotorFieldIndex = 1:numel(rotorFields)
    if numel(parameters.rotors.(rotorFields{rotorFieldIndex})) ~= rotorCount
        error('evtol:invalidRotorTable', 'rotors.%s must have one entry per rotor (%d).', ...
            rotorFields{rotorFieldIndex}, rotorCount);
    end
end
if any(abs(parameters.rotors.spinDirection) ~= 1)
    error('evtol:invalidSpinDirection', 'rotors.spinDirection entries must be +1 or -1.');
end
if any(parameters.rotors.speedMinimum_radps > parameters.rotors.speedMaximum_radps)
    error('evtol:invalidRotorSpeedLimits', ...
        'rotors.speedMinimum_radps exceeds rotors.speedMaximum_radps.');
end

if parameters.control.innerLoopRate_Hz < parameters.control.outerLoopRate_Hz
    error('evtol:invalidLoopRates', ...
        'control.innerLoopRate_Hz (%g) must not be slower than control.outerLoopRate_Hz (%g).', ...
        parameters.control.innerLoopRate_Hz, parameters.control.outerLoopRate_Hz);
end
ratio = parameters.control.innerLoopRate_Hz / parameters.control.outerLoopRate_Hz;
if abs(ratio - round(ratio)) > 1e-9
    error('evtol:invalidLoopRates', ...
        'control.innerLoopRate_Hz must be an integer multiple of control.outerLoopRate_Hz.');
end
if parameters.control.computationDelay_samples < 0 || ...
    parameters.control.computationDelay_samples ~= ...
    round(parameters.control.computationDelay_samples)
    error('evtol:invalidDelay', 'control.computationDelay_samples must be a non-negative integer.');
end
if numel(parameters.control.pseudoControlWeights) ~= 5 || ...
    any(parameters.control.pseudoControlWeights <= 0)
    error('evtol:invalidWeights', ...
        'control.pseudoControlWeights needs 5 positive entries [fx fz p q r].');
end
if ~any(strcmp(parameters.control.type, {'indi', 'ndi'}))
    error('evtol:invalidControllerType', 'control.type must be ''indi'' or ''ndi''.');
end
if ~any(strcmp(parameters.failure.mode, {'stopped', 'stuck', 'partial'}))
    error('evtol:invalidFailureMode', ...
        'failure.mode must be ''stopped'', ''stuck'' or ''partial''.');
end
if parameters.failure.rotorIndex < 0 || parameters.failure.rotorIndex > rotorCount
    error('evtol:invalidFailureRotor', ...
        'failure.rotorIndex must be 0 (none) or a rotor index up to %d.', rotorCount);
end
end

function requirePositive(value, name)
if ~isscalar(value) || ~isfinite(value) || value <= 0
    error('evtol:nonPositiveParameter', '%s must be a positive finite scalar, got %g.', name, ...
        value);
end
end
