function validateParameters(p)
%VALIDATEPARAMETERS Rejects physically meaningless parameter sets with a named error.

requirePositive(p.vehicle.mass_kg, 'vehicle.mass_kg');
requirePositive(p.environment.airDensity_kgpm3, 'environment.airDensity_kgpm3');
requirePositive(p.wing.area_m2, 'wing.area_m2');
requirePositive(p.wing.span_m, 'wing.span_m');
requirePositive(p.wing.meanChord_m, 'wing.meanChord_m');
requirePositive(p.rotors.thrustCoefficient_Npradps2, 'rotors.thrustCoefficient_Npradps2');
requirePositive(p.rotors.motorTimeConstant_s, 'rotors.motorTimeConstant_s');
requirePositive(p.control.innerLoopRate_Hz, 'control.innerLoopRate_Hz');
requirePositive(p.control.outerLoopRate_Hz, 'control.outerLoopRate_Hz');
requirePositive(p.sensors.attitudeErrorCorrelationTime_s, 'sensors.attitudeErrorCorrelationTime_s');
requirePositive(p.control.yawNaturalFrequency_radps, 'control.yawNaturalFrequency_radps');
requirePositive(p.control.effectorChangeWeight, 'control.effectorChangeWeight');
requirePositive(p.control.abortDeceleration_mps2, 'control.abortDeceleration_mps2');
requirePositive(p.control.forwardCapacityPitchFadeDynamicPressure_Pa, 'control.forwardCapacityPitchFadeDynamicPressure_Pa');

inertia = p.vehicle.inertia_kgm2;
if ~isequal(size(inertia), [3, 3]) || norm(inertia - inertia', 'fro') > 1e-12 || min(eig(inertia)) <= 0
    error('evtol:invalidInertia', 'vehicle.inertia_kgm2 must be a symmetric positive definite 3x3 matrix.');
end

rotorCount = size(p.rotors.positionBody_m, 2);
if size(p.rotors.positionBody_m, 1) ~= 3
    error('evtol:invalidRotorTable', 'rotors.positionBody_m must have 3 rows (x, y, z).');
end
rotorFields = {'isTilting', 'spinDirection', 'speedMinimum_radps', 'speedMaximum_radps', 'thrustScale', 'cantAngle_rad'};
for k = 1:numel(rotorFields)
    if numel(p.rotors.(rotorFields{k})) ~= rotorCount
        error('evtol:invalidRotorTable', 'rotors.%s must have one entry per rotor (%d).', rotorFields{k}, rotorCount);
    end
end
if any(abs(p.rotors.spinDirection) ~= 1)
    error('evtol:invalidSpinDirection', 'rotors.spinDirection entries must be +1 or -1.');
end
if any(p.rotors.speedMinimum_radps > p.rotors.speedMaximum_radps)
    error('evtol:invalidRotorSpeedLimits', 'rotors.speedMinimum_radps exceeds rotors.speedMaximum_radps.');
end

if p.control.innerLoopRate_Hz < p.control.outerLoopRate_Hz
    error('evtol:invalidLoopRates', ...
        'control.innerLoopRate_Hz (%g) must not be slower than control.outerLoopRate_Hz (%g).', ...
        p.control.innerLoopRate_Hz, p.control.outerLoopRate_Hz);
end
ratio = p.control.innerLoopRate_Hz / p.control.outerLoopRate_Hz;
if abs(ratio - round(ratio)) > 1e-9
    error('evtol:invalidLoopRates', 'control.innerLoopRate_Hz must be an integer multiple of control.outerLoopRate_Hz.');
end
if p.control.computationDelay_samples < 0 || p.control.computationDelay_samples ~= round(p.control.computationDelay_samples)
    error('evtol:invalidDelay', 'control.computationDelay_samples must be a non-negative integer.');
end
if numel(p.control.pseudoControlWeights) ~= 5 || any(p.control.pseudoControlWeights <= 0)
    error('evtol:invalidWeights', 'control.pseudoControlWeights needs 5 positive entries [fx fz p q r].');
end
if ~any(strcmp(p.control.type, {'indi', 'ndi'}))
    error('evtol:invalidControllerType', 'control.type must be ''indi'' or ''ndi''.');
end
if ~any(strcmp(p.failure.mode, {'stopped', 'stuck', 'partial'}))
    error('evtol:invalidFailureMode', 'failure.mode must be ''stopped'', ''stuck'' or ''partial''.');
end
if p.failure.rotorIndex < 0 || p.failure.rotorIndex > rotorCount
    error('evtol:invalidFailureRotor', 'failure.rotorIndex must be 0 (none) or a rotor index up to %d.', rotorCount);
end
end

function requirePositive(value, name)
if ~isscalar(value) || ~isfinite(value) || value <= 0
    error('evtol:nonPositiveParameter', '%s must be a positive finite scalar, got %g.', name, value);
end
end
