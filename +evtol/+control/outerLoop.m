function controller = outerLoop(controller, measurement, reference, specificForceFiltered, ...
    effectorFiltered, parameters)
%OUTERLOOP Position and velocity control producing an attitude reference, body x/z specific-force
%   commands and a tilt command. Pitch follows the minimum-power trim schedule unless the tilting
%   rotors cannot supply the needed forward force (hover), in which case the vehicle pitches like a
%   multirotor. That multirotor pitch fades out as dynamic pressure builds, so at speed it cannot
%   fight the wing, for example when an abort from cruise starts decelerating.
outerStep = 1 / parameters.control.outerLoopRate_Hz;
gravity = parameters.environment.gravity_mps2;
rotorCount = parameters.derived.rotorCount;

positionError = reference.positionNed_m - measurement.positionNed_m;
velocityError = reference.velocityNed_mps - measurement.velocityNed_mps;
integralLimit = parameters.control.positionErrorIntegralLimit_meterSeconds;
controller.positionErrorIntegral = evtol.math.clamp(controller.positionErrorIntegral + ...
    positionError * outerStep, -integralLimit, integralLimit);
accelerationCommand = reference.accelerationNed_mps2 + ...
    parameters.derived.positionGain_1ps2 * positionError ...
    + parameters.derived.velocityGain_1ps * velocityError + ...
        parameters.control.positionIntegralGain_1ps3 * controller.positionErrorIntegral;
horizontalNorm = norm(accelerationCommand(1:2));
if horizontalNorm > parameters.control.maximumHorizontalAcceleration_mps2
    accelerationCommand(1:2) = accelerationCommand(1:2) * ...
        parameters.control.maximumHorizontalAcceleration_mps2 / horizontalNorm;
end
accelerationCommand(3) = evtol.math.clamp(accelerationCommand(3), ...
    -parameters.control.maximumVerticalAcceleration_mps2, ...
    parameters.control.maximumVerticalAcceleration_mps2);

specificForceCommandNed = accelerationCommand - [0; 0; gravity];
loadLimit = parameters.control.maximumLoadFactor * gravity;
if norm(specificForceCommandNed) > loadLimit
    specificForceCommandNed = specificForceCommandNed * loadLimit / norm(specificForceCommandNed);
end

yaw = reference.heading_rad;
headingRotation = [cos(yaw), -sin(yaw), 0; sin(yaw), cos(yaw), 0; 0, 0, 1];
specificForceHeading = headingRotation' * specificForceCommandNed;

velocityAirBody = measurement.velocityAirBody_mps;
airspeed = norm(velocityAirBody);
axesBody = evtol.model.rotorAxes(measurement.tilt_rad, parameters);
axialAirspeed = velocityAirBody' * axesBody;
[thrustMinimum, thrustMaximum] = evtol.trim.thrustLimits(axialAirspeed, parameters);
usable = ~controller.detectedFailure;
forwardPerThrust = axesBody(1, :) / parameters.vehicle.mass_kg;
passiveForward = specificForceFiltered(1) - forwardPerThrust * effectorFiltered(1:rotorCount);
forwardLow = passiveForward + ...
    sum(min(forwardPerThrust(usable) .* thrustMinimum(usable), ...
    forwardPerThrust(usable) .* thrustMaximum(usable)));
forwardHigh = passiveForward + ...
    sum(max(forwardPerThrust(usable) .* thrustMinimum(usable), ...
    forwardPerThrust(usable) .* thrustMaximum(usable)));

scheduleAirspeed = evtol.math.clamp(airspeed, parameters.schedule.airspeed_mps(1), ...
    parameters.schedule.airspeed_mps(end));
schedulePitch = interp1(parameters.schedule.airspeed_mps, parameters.schedule.pitch_rad, ...
    scheduleAirspeed);
liftRotorUpwardSpecificForce = -sum(axesBody(3, ~parameters.rotors.isTilting) .* ...
    effectorFiltered(~parameters.rotors.isTilting)') / parameters.vehicle.mass_kg;
controller.pitchTrimCorrection = updatePitchTrimCorrection(controller.pitchTrimCorrection, ...
    liftRotorUpwardSpecificForce, controller.unachievedVerticalSpecificForce, airspeed, ...
        outerStep, parameters);
preferredPitch = schedulePitch + controller.pitchTrimCorrection;

forwardCosine = specificForceHeading(1);
forwardSine = -specificForceHeading(3);
pitch = pitchMeetingForwardCapacity(preferredPitch, forwardCosine, forwardSine, forwardLow, ...
    forwardHigh);
if pitch < preferredPitch
    dynamicPressure = 0.5 * parameters.environment.airDensity_kgpm3 * airspeed^2;
    noseDownShare = max(0, 1 - dynamicPressure / ...
        parameters.control.forwardCapacityPitchFadeDynamicPressure_Pa);
    pitch = preferredPitch + noseDownShare * (pitch - preferredPitch);
end
groundSpeed = norm(measurement.velocityNed_mps);
flightPathAngle = 0;
if groundSpeed > 5
    flightPathAngle = asin(evtol.math.clamp(-measurement.velocityNed_mps(3) / groundSpeed, -1, 1));
end
pitch = min(pitch, flightPathAngle + parameters.control.maximumAngleOfAttack_rad);
pitch = evtol.math.clamp(pitch, parameters.control.pitchLimits_rad(1), ...
    parameters.control.pitchLimits_rad(2));

forwardSpecificForce = forwardCosine * cos(pitch) + forwardSine * sin(pitch);
verticalComponent = min(sin(pitch) * specificForceHeading(1) + ...
    cos(pitch) * specificForceHeading(3), -0.2 * gravity);
roll = evtol.math.clamp(atan2(specificForceHeading(2), -verticalComponent), ...
    -parameters.control.rollLimit_rad, parameters.control.rollLimit_rad);
verticalSpecificForce = -hypot(specificForceHeading(2), verticalComponent);

scheduleSpeed = evtol.math.clamp(reference.forwardSpeed_mps, ...
    parameters.schedule.airspeed_mps(1), parameters.schedule.airspeed_mps(end));
scheduledTilt = interp1(parameters.schedule.airspeed_mps, parameters.schedule.tilt_rad, ...
    scheduleSpeed);
forwardAccelerationReference = [cos(yaw), sin(yaw)] * reference.accelerationNed_mps2(1:2);
tiltingThrustBudget = parameters.control.tiltingThrustShareForAcceleration * ...
    sum(thrustMaximum(parameters.rotors.isTilting & usable));
tiltForAcceleration = asin(evtol.math.clamp(parameters.vehicle.mass_kg * ...
    max(forwardAccelerationReference, 0) / max(tiltingThrustBudget, eps), 0, 1));
controller.tiltCommand = max(scheduledTilt, tiltForAcceleration);
if isfield(reference, 'attitudeOffset_rad')
    roll = roll + reference.attitudeOffset_rad(1);
    pitch = pitch + reference.attitudeOffset_rad(2);
    yaw = yaw + reference.attitudeOffset_rad(3);
end
controller.quaternionReference = evtol.math.eulerToQuaternion(roll, pitch, yaw);
controller.specificForceCommandBody = [forwardSpecificForce; verticalSpecificForce];
controller.accelerationCommandNed = accelerationCommand;
end

function correction = updatePitchTrimCorrection(correction, liftRotorUpwardSpecificForce, ...
    unachievedVertical, airspeed, outerStep, parameters)
%Moves lift from the lift rotors onto the wing by raising pitch, and lowers pitch when the wing
%already makes more lift than needed with the lift rotors idle.
dynamicPressure = 0.5 * parameters.environment.airDensity_kgpm3 * airspeed^2;
if dynamicPressure < parameters.control.liftTrimMinimumDynamicPressure_Pa
    correction = correction * exp(-outerStep / parameters.control.liftTrimTimeConstant_s);
    return
end
liftPerRadian = dynamicPressure * parameters.wing.area_m2 * ...
    parameters.wing.coefficients.liftSlope / parameters.vehicle.mass_kg;
pitchNeeded = (parameters.control.liftSharingGain * liftRotorUpwardSpecificForce - ...
    unachievedVertical) / liftPerRadian;
correction = correction + outerStep * pitchNeeded / parameters.control.liftTrimTimeConstant_s;
correction = evtol.math.clamp(correction, -parameters.control.liftTrimCorrectionLimit_rad, ...
    parameters.control.liftTrimCorrectionLimit_rad);
end

function pitch = pitchMeetingForwardCapacity(preferredPitch, cosineCoefficient, sineCoefficient, ...
    forwardLow, forwardHigh)
forwardAtPreferred = cosineCoefficient * cos(preferredPitch) + ...
    sineCoefficient * sin(preferredPitch);
if forwardAtPreferred >= forwardLow && forwardAtPreferred <= forwardHigh
    pitch = preferredPitch;
    return
end
target = min(max(forwardAtPreferred, forwardLow), forwardHigh);
amplitude = hypot(cosineCoefficient, sineCoefficient);
phase = atan2(sineCoefficient, cosineCoefficient);
offset = acos(max(-1, min(1, target / max(amplitude, eps))));
candidates = phase + [offset, -offset];
distance = abs(atan2(sin(candidates - preferredPitch), cos(candidates - preferredPitch)));
[~, closest] = min(distance);
pitch = preferredPitch + ...
    atan2(sin(candidates(closest) - preferredPitch), cos(candidates(closest) - preferredPitch));
end
