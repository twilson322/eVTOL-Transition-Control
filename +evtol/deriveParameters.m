function p = deriveParameters(p)
%DERIVEPARAMETERS Adds quantities computed from the tunable parameters.
%   Call after any edit to the tunable fields so derived values never go stale.

evtol.validateParameters(p);

rotorCount = size(p.rotors.positionBody_m, 2);
p.derived.rotorCount = rotorCount;
p.derived.surfaceCount = 3;
p.derived.effectorCount = rotorCount + p.derived.surfaceCount;
p.derived.rotorArmBody_m = p.rotors.positionBody_m - p.vehicle.centerOfGravityOffsetBody_m;
p.derived.verticalRotorAxes = [zeros(2, rotorCount); -ones(1, rotorCount)];
p.derived.cantSine = sin(p.rotors.cantAngle_rad);
p.derived.cantCosine = cos(p.rotors.cantAngle_rad);
p.derived.inverseInertia_1pkgm2 = inv(p.vehicle.inertia_kgm2);
p.derived.aspectRatio = p.wing.span_m^2 / p.wing.area_m2;
p.derived.diskArea_m2 = pi * p.rotors.diskRadius_m^2;

p.derived.innerLoopStep_s = 1 / p.control.innerLoopRate_Hz;
p.derived.plantStep_s = p.derived.innerLoopStep_s / p.simulation.plantSubsteps;
p.derived.attitudeErrorDecay = exp(-p.derived.innerLoopStep_s / p.sensors.attitudeErrorCorrelationTime_s);
p.derived.outerLoopEveryNSteps = max(1, round(p.control.innerLoopRate_Hz / p.control.outerLoopRate_Hz));
p.derived.navigationEveryNSteps = max(1, round(p.control.innerLoopRate_Hz / p.sensors.navigationRate_Hz));

stateIndex.position = 1:3;
stateIndex.velocity = 4:6;
stateIndex.quaternion = 7:10;
stateIndex.bodyRate = 11:13;
stateIndex.rotorSpeed = 13 + (1:rotorCount);
stateIndex.surface = 13 + rotorCount + (1:3);
stateIndex.tilt = 13 + rotorCount + 4;
p.derived.stateIndex = stateIndex;
p.derived.stateCount = stateIndex.tilt;

[p.derived.filterStateMatrix, p.derived.filterInputMatrix] = discreteSecondOrderFilter( ...
    p.control.indiFilterCutoff_radps, p.control.indiFilterDamping, p.derived.innerLoopStep_s);

omega = p.control.attitudeNaturalFrequency_radps;
zeta = p.control.attitudeDamping;
p.derived.attitudeGain_1ps = omega / (2 * zeta);
p.derived.rateGain_1ps = 2 * zeta * omega;
p.derived.yawAttitudeGain_1ps = p.control.yawNaturalFrequency_radps^2 / p.derived.rateGain_1ps;

omega = p.control.positionNaturalFrequency_radps;
zeta = p.control.positionDamping;
p.derived.positionGain_1ps2 = omega^2;
p.derived.velocityGain_1ps = 2 * zeta * omega;

p.derived.missionTimes = evtol.guidance.missionPhaseTimes(p.mission);
if isempty(p.simulation.duration_s)
    p.derived.duration_s = p.derived.missionTimes.end_s;
else
    p.derived.duration_s = p.simulation.duration_s;
end
end

function [stateMatrix, inputMatrix] = discreteSecondOrderFilter(naturalFrequency, damping, sampleTime)
continuousState = [0, 1; -naturalFrequency^2, -2 * damping * naturalFrequency];
continuousInput = [0; naturalFrequency^2];
augmented = expm([continuousState, continuousInput; zeros(1, 3)] * sampleTime);
stateMatrix = augmented(1:2, 1:2);
inputMatrix = augmented(1:2, 3);
end
