function [controller, appliedCommand, telemetry] = controllerStep(controller, measurement, ...
    reference, parameters, time)
%CONTROLLERSTEP One inner-loop period: INDI (or NDI baseline) force and attitude control with
%   constrained allocation, the outer loop at its own rate, failure detection and the delay line.
rotorCount = parameters.derived.rotorCount;
filterState = parameters.derived.filterStateMatrix;
filterInput = parameters.derived.filterInputMatrix;

controller.gyroFilter = filterState * controller.gyroFilter + filterInput * measurement.gyro_radps';
controller.specificForceFilter = filterState * controller.specificForceFilter + ...
    filterInput * measurement.specificForce_mps2';
rateFiltered = controller.gyroFilter(1, :)';
angularAccelerationFiltered = controller.gyroFilter(2, :)';
specificForceFiltered = controller.specificForceFilter(1, :)';

velocityAirBody = measurement.velocityAirBody_mps;
axialAirspeed = velocityAirBody' * evtol.model.rotorAxes(measurement.tilt_rad, parameters);
thrustEstimate = evtol.model.rotorThrust(measurement.rotorSpeed_radps, axialAirspeed, parameters);
effectorMeasured = [thrustEstimate, measurement.surface_rad];
controller.effectorFilter = filterState * controller.effectorFilter + ...
    filterInput * effectorMeasured;
effectorFiltered = controller.effectorFilter(1, :)';

if parameters.control.abortTransitionOnFailure && any(controller.detectedFailure)
    if ~controller.abortActive
        controller.abortActive = true;
        controller.abortState.time_s = time;
        controller.abortState.heading_rad = reference.heading_rad;
        controller.abortState.positionNed_m = measurement.positionNed_m;
        controller.abortState.forwardSpeed_mps = max(0, ...
            [cos(reference.heading_rad), sin(reference.heading_rad)] * ...
            measurement.velocityNed_mps(1:2));
    end
    reference = evtol.guidance.abortReference(time, controller.abortState, parameters);
end
if parameters.control.releaseHeadingOnFailure && any(controller.detectedFailure)
    [~, ~, measuredHeading] = evtol.math.quaternionToEuler(measurement.quaternion);
    reference.heading_rad = measuredHeading;
end
controller.activeReference = reference;
if mod(controller.stepCount, parameters.derived.outerLoopEveryNSteps) == 0
    controller = evtol.control.outerLoop(controller, measurement, reference, ...
        specificForceFiltered, effectorFiltered, parameters);
end

rateCommand = evtol.control.attitudeRateCommand(measurement.quaternion, ...
    controller.quaternionReference, ...
    parameters.derived.attitudeGain_1ps, parameters.derived.yawAttitudeGain_1ps);
angularAccelerationCommand = parameters.derived.rateGain_1ps * (rateCommand - rateFiltered);

disabledRotors = controller.detectedFailure;
effectiveness = evtol.control.controlEffectiveness(velocityAirBody, measurement.tilt_rad, ...
    measurement.rotorSpeed_radps, disabledRotors, parameters);
[thrustMinimum, thrustMaximum] = evtol.trim.thrustLimits(axialAirspeed, parameters);
lowerBound = [thrustMinimum(:); -parameters.surfaces.deflectionLimit_rad(:)];
upperBound = [thrustMaximum(:);  parameters.surfaces.deflectionLimit_rad(:)];
lowerBound(disabledRotors) = 0;
upperBound(disabledRotors) = 0;

airspeed = norm(velocityAirBody);
liftRotorPenalty = 1 + parameters.control.liftRotorPreferenceGain_pmps * ...
    max(0, airspeed - parameters.control.liftRotorPreferenceStartAirspeed_mps);
thrustRange = parameters.rotors.thrustCoefficient_Npradps2 * ...
    parameters.rotors.speedMaximum_radps.^2;
preferenceWeights = [1 ./ thrustRange, 1 ./ parameters.surfaces.deflectionLimit_rad]';
preferenceWeights(~parameters.rotors.isTilting) = ...
    preferenceWeights(~parameters.rotors.isTilting) * liftRotorPenalty;
preferredEffector = zeros(rotorCount + 3, 1);

if strcmp(parameters.control.type, 'indi')
    pseudoControlDemand = [controller.specificForceCommandBody - specificForceFiltered([1, 3]);
                           angularAccelerationCommand - angularAccelerationFiltered];
    effectorReference = effectorFiltered;
else
    [aeroForce, aeroMoment] = evtol.model.aerodynamicLoads(velocityAirBody, rateFiltered, ...
        zeros(3, 1), parameters);
    inertia = parameters.vehicle.inertia_kgm2;
    gyroscopicMoment = cross(rateFiltered, inertia * rateFiltered);
    passiveAngularAcceleration = parameters.derived.inverseInertia_1pkgm2 * ...
        (aeroMoment - gyroscopicMoment);
    pseudoControlDemand = [controller.specificForceCommandBody - ...
        aeroForce([1, 3]) / parameters.vehicle.mass_kg;
                           angularAccelerationCommand - passiveAngularAcceleration];
    effectorReference = zeros(rotorCount + 3, 1);
end

[effectorCommand, achievedPseudoControl, controller.warmStart, ...
    allocationConverged] = evtol.control.allocateEffectors( ...
    effectiveness, pseudoControlDemand, effectorReference, lowerBound, upperBound, ...
    preferredEffector, preferenceWeights, controller.warmStart, parameters);
controller.unachievedVerticalSpecificForce = pseudoControlDemand(2) - achievedPseudoControl(2);

thrustCommand = effectorCommand(1:rotorCount)';
thrustCommand(disabledRotors) = 0;
command.rotorSpeed_radps = evtol.model.rotorSpeedForThrust(thrustCommand, axialAirspeed, ...
    parameters);
command.rotorSpeed_radps(disabledRotors) = 0;
command.surface_rad = effectorCommand(rotorCount + (1:3))';
command.tilt_rad = controller.tiltCommand;

controller.delayLine = [controller.delayLine(2:end), command];
appliedCommand = controller.delayLine(1);
controller = evtol.control.updateFailureDetector(controller, appliedCommand, measurement, time, ...
    parameters);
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
