function [controller, appliedCommand, telemetry] = controllerStep(controller, measurement, reference, p, time)
%CONTROLLERSTEP One inner-loop period: INDI (or NDI baseline) force and attitude control with
%   constrained allocation, the outer loop at its own rate, failure detection and the delay line.
rotorCount = p.derived.rotorCount;
filterState = p.derived.filterStateMatrix;
filterInput = p.derived.filterInputMatrix;

controller.gyroFilter = filterState * controller.gyroFilter + filterInput * measurement.gyro_radps';
controller.specificForceFilter = filterState * controller.specificForceFilter + filterInput * measurement.specificForce_mps2';
rateFiltered = controller.gyroFilter(1, :)';
angularAccelerationFiltered = controller.gyroFilter(2, :)';
specificForceFiltered = controller.specificForceFilter(1, :)';

velocityAirBody = measurement.velocityAirBody_mps;
axialAirspeed = velocityAirBody' * evtol.model.rotorAxes(measurement.tilt_rad, p);
thrustEstimate = evtol.model.rotorThrust(measurement.rotorSpeed_radps, axialAirspeed, p);
effectorMeasured = [thrustEstimate, measurement.surface_rad];
controller.effectorFilter = filterState * controller.effectorFilter + filterInput * effectorMeasured;
effectorFiltered = controller.effectorFilter(1, :)';

if p.control.abortTransitionOnFailure && any(controller.detectedFailure)
    if ~controller.abortActive
        controller.abortActive = true;
        controller.abortState.time_s = time;
        controller.abortState.heading_rad = reference.heading_rad;
        controller.abortState.positionNed_m = measurement.positionNed_m;
        controller.abortState.forwardSpeed_mps = max(0, [cos(reference.heading_rad), sin(reference.heading_rad)] * measurement.velocityNed_mps(1:2));
    end
    reference = evtol.guidance.abortReference(time, controller.abortState, p);
end
if p.control.releaseHeadingOnFailure && any(controller.detectedFailure)
    [~, ~, measuredHeading] = evtol.math.quaternionToEuler(measurement.quaternion);
    reference.heading_rad = measuredHeading;
end
controller.activeReference = reference;
if mod(controller.stepCount, p.derived.outerLoopEveryNSteps) == 0
    controller = evtol.control.outerLoop(controller, measurement, reference, specificForceFiltered, effectorFiltered, p);
end

rateCommand = evtol.control.attitudeRateCommand(measurement.quaternion, controller.quaternionReference, ...
    p.derived.attitudeGain_1ps, p.derived.yawAttitudeGain_1ps);
angularAccelerationCommand = p.derived.rateGain_1ps * (rateCommand - rateFiltered);

disabledRotors = controller.detectedFailure;
effectiveness = evtol.control.controlEffectiveness(velocityAirBody, measurement.tilt_rad, measurement.rotorSpeed_radps, disabledRotors, p);
[thrustMinimum, thrustMaximum] = evtol.trim.thrustLimits(axialAirspeed, p);
lowerBound = [thrustMinimum(:); -p.surfaces.deflectionLimit_rad(:)];
upperBound = [thrustMaximum(:);  p.surfaces.deflectionLimit_rad(:)];
lowerBound(disabledRotors) = 0;
upperBound(disabledRotors) = 0;

airspeed = norm(velocityAirBody);
liftRotorPenalty = 1 + p.control.liftRotorPreferenceGain_pmps * max(0, airspeed - p.control.liftRotorPreferenceStartAirspeed_mps);
thrustRange = p.rotors.thrustCoefficient_Npradps2 * p.rotors.speedMaximum_radps.^2;
preferenceWeights = [1 ./ thrustRange, 1 ./ p.surfaces.deflectionLimit_rad]';
preferenceWeights(~p.rotors.isTilting) = preferenceWeights(~p.rotors.isTilting) * liftRotorPenalty;
preferredEffector = zeros(rotorCount + 3, 1);

if strcmp(p.control.type, 'indi')
    pseudoControlDemand = [controller.specificForceCommandBody - specificForceFiltered([1, 3]);
                           angularAccelerationCommand - angularAccelerationFiltered];
    effectorReference = effectorFiltered;
else
    [aeroForce, aeroMoment] = evtol.model.aerodynamicLoads(velocityAirBody, rateFiltered, zeros(3, 1), p);
    inertia = p.vehicle.inertia_kgm2;
    gyroscopicMoment = cross(rateFiltered, inertia * rateFiltered);
    passiveAngularAcceleration = p.derived.inverseInertia_1pkgm2 * (aeroMoment - gyroscopicMoment);
    pseudoControlDemand = [controller.specificForceCommandBody - aeroForce([1, 3]) / p.vehicle.mass_kg;
                           angularAccelerationCommand - passiveAngularAcceleration];
    effectorReference = zeros(rotorCount + 3, 1);
end

[effectorCommand, achievedPseudoControl, controller.warmStart, allocationConverged] = evtol.control.allocateEffectors( ...
    effectiveness, pseudoControlDemand, effectorReference, lowerBound, upperBound, ...
    preferredEffector, preferenceWeights, controller.warmStart, p);
controller.unachievedVerticalSpecificForce = pseudoControlDemand(2) - achievedPseudoControl(2);

thrustCommand = effectorCommand(1:rotorCount)';
thrustCommand(disabledRotors) = 0;
command.rotorSpeed_radps = evtol.model.rotorSpeedForThrust(thrustCommand, axialAirspeed, p);
command.rotorSpeed_radps(disabledRotors) = 0;
command.surface_rad = effectorCommand(rotorCount + (1:3))';
command.tilt_rad = controller.tiltCommand;

controller.delayLine = [controller.delayLine(2:end), command];
appliedCommand = controller.delayLine(1);
controller = evtol.control.updateFailureDetector(controller, appliedCommand, measurement, time, p);
controller.lastEffectorCommand = effectorCommand;
controller.stepCount = controller.stepCount + 1;

if nargout > 2
    telemetry.rateCommand_radps = rateCommand;
    telemetry.angularAccelerationCommand_radps2 = angularAccelerationCommand;
    telemetry.angularAccelerationFiltered_radps2 = angularAccelerationFiltered;
    telemetry.pseudoControlDemand = pseudoControlDemand;
    telemetry.achievedPseudoControl = achievedPseudoControl;
    telemetry.effectorCommand = effectorCommand;
    telemetry.allocationConverged = allocationConverged;
    atUpper = effectorCommand >= upperBound - 1e-6 & upperBound > lowerBound;
    atLower = effectorCommand <= lowerBound + 1e-6 & upperBound > lowerBound;
    telemetry.saturated = atUpper | ([false(rotorCount, 1); true(3, 1)] & atLower);
end
end
