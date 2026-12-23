function parameters = deriveParameters(parameters)
%DERIVEPARAMETERS Adds quantities computed from the tunable parameters.
%   Call after any edit to the tunable fields so derived values never go stale.

evtol.validateParameters(parameters);

rotorCount = size(parameters.rotors.positionBody_m, 2);
parameters.derived.rotorCount = rotorCount;
parameters.derived.surfaceCount = 3;
parameters.derived.effectorCount = rotorCount + parameters.derived.surfaceCount;
parameters.derived.rotorArmBody_m = parameters.rotors.positionBody_m - ...
    parameters.vehicle.centerOfGravityOffsetBody_m;
parameters.derived.verticalRotorAxes = [zeros(2, rotorCount); -ones(1, rotorCount)];
parameters.derived.cantSine = sin(parameters.rotors.cantAngle_rad);
parameters.derived.cantCosine = cos(parameters.rotors.cantAngle_rad);
parameters.derived.inverseInertia_1pkgm2 = inv(parameters.vehicle.inertia_kgm2);
parameters.derived.aspectRatio = parameters.wing.span_m^2 / parameters.wing.area_m2;
parameters.derived.diskArea_m2 = pi * parameters.rotors.diskRadius_m^2;

parameters.derived.innerLoopStep_s = 1 / parameters.control.innerLoopRate_Hz;
parameters.derived.plantStep_s = parameters.derived.innerLoopStep_s / ...
    parameters.simulation.plantSubsteps;
parameters.derived.attitudeErrorDecay = exp(-parameters.derived.innerLoopStep_s / ...
    parameters.sensors.attitudeErrorCorrelationTime_s);
parameters.derived.outerLoopEveryNSteps = max(1, ...
    round(parameters.control.innerLoopRate_Hz / parameters.control.outerLoopRate_Hz));
parameters.derived.navigationEveryNSteps = max(1, ...
    round(parameters.control.innerLoopRate_Hz / parameters.sensors.navigationRate_Hz));

stateIndex.position = 1:3;
stateIndex.velocity = 4:6;
stateIndex.quaternion = 7:10;
stateIndex.bodyRate = 11:13;
stateIndex.rotorSpeed = 13 + (1:rotorCount);
stateIndex.surface = 13 + rotorCount + (1:3);
stateIndex.tilt = 13 + rotorCount + 4;
parameters.derived.stateIndex = stateIndex;
parameters.derived.stateCount = stateIndex.tilt;

[parameters.derived.filterStateMatrix, parameters.derived.filterInputMatrix] = ...
    discreteSecondOrderFilter( ...
    parameters.control.indiFilterCutoff_radps, parameters.control.indiFilterDamping, ...
        parameters.derived.innerLoopStep_s);

omega = parameters.control.attitudeNaturalFrequency_radps;
zeta = parameters.control.attitudeDamping;
parameters.derived.attitudeGain_1ps = omega / (2 * zeta);
parameters.derived.rateGain_1ps = 2 * zeta * omega;
parameters.derived.yawAttitudeGain_1ps = parameters.control.yawNaturalFrequency_radps^2 / ...
    parameters.derived.rateGain_1ps;

omega = parameters.control.positionNaturalFrequency_radps;
zeta = parameters.control.positionDamping;
parameters.derived.positionGain_1ps2 = omega^2;
parameters.derived.velocityGain_1ps = 2 * zeta * omega;

parameters.derived.missionTimes = evtol.guidance.missionPhaseTimes(parameters.mission);
if isempty(parameters.simulation.duration_s)
    parameters.derived.duration_s = parameters.derived.missionTimes.end_s;
else
    parameters.derived.duration_s = parameters.simulation.duration_s;
end
end

function [stateMatrix, inputMatrix] = discreteSecondOrderFilter(naturalFrequency, damping, ...
    sampleTime)
continuousState = [0, 1; -naturalFrequency^2, -2 * damping * naturalFrequency];
continuousInput = [0; naturalFrequency^2];
augmented = expm([continuousState, continuousInput; zeros(1, 3)] * sampleTime);
stateMatrix = augmented(1:2, 1:2);
inputMatrix = augmented(1:2, 3);
end
