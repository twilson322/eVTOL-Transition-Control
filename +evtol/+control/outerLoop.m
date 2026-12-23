function controller = outerLoop(controller, measurement, reference, specificForceFiltered, effectorFiltered, p)
%OUTERLOOP Position and velocity control producing an attitude reference, body x/z specific-force
%   commands and a tilt command. Pitch follows the minimum-power trim schedule unless the tilting
%   rotors cannot supply the needed forward force (hover), in which case the vehicle pitches like a multirotor.
%   That multirotor pitch fades out as dynamic pressure builds, so at speed it cannot fight the wing,
%   for example when an abort from cruise starts decelerating.
outerStep = 1 / p.control.outerLoopRate_Hz;
gravity = p.environment.gravity_mps2;
rotorCount = p.derived.rotorCount;

positionError = reference.positionNed_m - measurement.positionNed_m;
velocityError = reference.velocityNed_mps - measurement.velocityNed_mps;
integralLimit = p.control.positionErrorIntegralLimit_meterSeconds;
controller.positionErrorIntegral = evtol.math.clamp(controller.positionErrorIntegral + positionError * outerStep, -integralLimit, integralLimit);
accelerationCommand = reference.accelerationNed_mps2 + p.derived.positionGain_1ps2 * positionError ...
    + p.derived.velocityGain_1ps * velocityError + p.control.positionIntegralGain_1ps3 * controller.positionErrorIntegral;
horizontalNorm = norm(accelerationCommand(1:2));
if horizontalNorm > p.control.maximumHorizontalAcceleration_mps2
    accelerationCommand(1:2) = accelerationCommand(1:2) * p.control.maximumHorizontalAcceleration_mps2 / horizontalNorm;
end
accelerationCommand(3) = evtol.math.clamp(accelerationCommand(3), -p.control.maximumVerticalAcceleration_mps2, p.control.maximumVerticalAcceleration_mps2);

specificForceCommandNed = accelerationCommand - [0; 0; gravity];
loadLimit = p.control.maximumLoadFactor * gravity;
if norm(specificForceCommandNed) > loadLimit
    specificForceCommandNed = specificForceCommandNed * loadLimit / norm(specificForceCommandNed);
end

yaw = reference.heading_rad;
headingRotation = [cos(yaw), -sin(yaw), 0; sin(yaw), cos(yaw), 0; 0, 0, 1];
specificForceHeading = headingRotation' * specificForceCommandNed;

velocityAirBody = measurement.velocityAirBody_mps;
airspeed = norm(velocityAirBody);
axesBody = evtol.model.rotorAxes(measurement.tilt_rad, p);
axialAirspeed = velocityAirBody' * axesBody;
[thrustMinimum, thrustMaximum] = evtol.trim.thrustLimits(axialAirspeed, p);
usable = ~controller.detectedFailure;
forwardPerThrust = axesBody(1, :) / p.vehicle.mass_kg;
passiveForward = specificForceFiltered(1) - forwardPerThrust * effectorFiltered(1:rotorCount);
forwardLow = passiveForward + sum(min(forwardPerThrust(usable) .* thrustMinimum(usable), forwardPerThrust(usable) .* thrustMaximum(usable)));
forwardHigh = passiveForward + sum(max(forwardPerThrust(usable) .* thrustMinimum(usable), forwardPerThrust(usable) .* thrustMaximum(usable)));

scheduleAirspeed = evtol.math.clamp(airspeed, p.schedule.airspeed_mps(1), p.schedule.airspeed_mps(end));
schedulePitch = interp1(p.schedule.airspeed_mps, p.schedule.pitch_rad, scheduleAirspeed);
liftRotorUpwardSpecificForce = -sum(axesBody(3, ~p.rotors.isTilting) .* effectorFiltered(~p.rotors.isTilting)') / p.vehicle.mass_kg;
controller.pitchTrimCorrection = updatePitchTrimCorrection(controller.pitchTrimCorrection, ...
    liftRotorUpwardSpecificForce, controller.unachievedVerticalSpecificForce, airspeed, outerStep, p);
preferredPitch = schedulePitch + controller.pitchTrimCorrection;

forwardCosine = specificForceHeading(1);
forwardSine = -specificForceHeading(3);
pitch = pitchMeetingForwardCapacity(preferredPitch, forwardCosine, forwardSine, forwardLow, forwardHigh);
if pitch < preferredPitch
    dynamicPressure = 0.5 * p.environment.airDensity_kgpm3 * airspeed^2;
    noseDownShare = max(0, 1 - dynamicPressure / p.control.forwardCapacityPitchFadeDynamicPressure_Pa);
    pitch = preferredPitch + noseDownShare * (pitch - preferredPitch);
end
groundSpeed = norm(measurement.velocityNed_mps);
flightPathAngle = 0;
if groundSpeed > 5
    flightPathAngle = asin(evtol.math.clamp(-measurement.velocityNed_mps(3) / groundSpeed, -1, 1));
end
pitch = min(pitch, flightPathAngle + p.control.maximumAngleOfAttack_rad);
pitch = evtol.math.clamp(pitch, p.control.pitchLimits_rad(1), p.control.pitchLimits_rad(2));

forwardSpecificForce = forwardCosine * cos(pitch) + forwardSine * sin(pitch);
verticalComponent = min(sin(pitch) * specificForceHeading(1) + cos(pitch) * specificForceHeading(3), -0.2 * gravity);
roll = evtol.math.clamp(atan2(specificForceHeading(2), -verticalComponent), -p.control.rollLimit_rad, p.control.rollLimit_rad);
verticalSpecificForce = -hypot(specificForceHeading(2), verticalComponent);

scheduleSpeed = evtol.math.clamp(reference.forwardSpeed_mps, p.schedule.airspeed_mps(1), p.schedule.airspeed_mps(end));
scheduledTilt = interp1(p.schedule.airspeed_mps, p.schedule.tilt_rad, scheduleSpeed);
forwardAccelerationReference = [cos(yaw), sin(yaw)] * reference.accelerationNed_mps2(1:2);
tiltingThrustBudget = p.control.tiltingThrustShareForAcceleration * sum(thrustMaximum(p.rotors.isTilting & usable));
tiltForAcceleration = asin(evtol.math.clamp(p.vehicle.mass_kg * max(forwardAccelerationReference, 0) / max(tiltingThrustBudget, eps), 0, 1));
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

function correction = updatePitchTrimCorrection(correction, liftRotorUpwardSpecificForce, unachievedVertical, airspeed, outerStep, p)
%Moves lift from the lift rotors onto the wing by raising pitch, and lowers pitch when the wing
%already makes more lift than needed with the lift rotors idle.
dynamicPressure = 0.5 * p.environment.airDensity_kgpm3 * airspeed^2;
if dynamicPressure < p.control.liftTrimMinimumDynamicPressure_Pa
    correction = correction * exp(-outerStep / p.control.liftTrimTimeConstant_s);
    return
end
liftPerRadian = dynamicPressure * p.wing.area_m2 * p.wing.coefficients.liftSlope / p.vehicle.mass_kg;
pitchNeeded = (p.control.liftSharingGain * liftRotorUpwardSpecificForce - unachievedVertical) / liftPerRadian;
correction = correction + outerStep * pitchNeeded / p.control.liftTrimTimeConstant_s;
correction = evtol.math.clamp(correction, -p.control.liftTrimCorrectionLimit_rad, p.control.liftTrimCorrectionLimit_rad);
end

function pitch = pitchMeetingForwardCapacity(preferredPitch, cosineCoefficient, sineCoefficient, forwardLow, forwardHigh)
forwardAtPreferred = cosineCoefficient * cos(preferredPitch) + sineCoefficient * sin(preferredPitch);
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
pitch = preferredPitch + atan2(sin(candidates(closest) - preferredPitch), cos(candidates(closest) - preferredPitch));
end
