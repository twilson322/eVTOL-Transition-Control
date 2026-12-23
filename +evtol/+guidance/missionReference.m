function reference = missionReference(time, parameters)
%MISSIONREFERENCE Smooth hover-to-cruise-to-hover reference along a fixed heading at constant
%   altitude. Speed ramps use a cubic smooth step, so acceleration starts and ends at zero.
times = parameters.derived.missionTimes;
cruiseSpeed = parameters.mission.cruiseAirspeed_mps;
rampDuration = times.rampDuration_s;
rampDistance = 0.5 * cruiseSpeed * rampDuration;

if time < times.accelerationStart_s
    distance = 0;
    speed = 0;
    acceleration = 0;
elseif time < times.accelerationEnd_s
    progress = (time - times.accelerationStart_s) / rampDuration;
    [ramp, rampSlope] = evtol.math.smoothStep(progress);
    speed = cruiseSpeed * ramp;
    acceleration = cruiseSpeed * rampSlope / rampDuration;
    distance = cruiseSpeed * rampDuration * (progress^3 - 0.5 * progress^4);
elseif time < times.decelerationStart_s
    speed = cruiseSpeed;
    acceleration = 0;
    distance = rampDistance + cruiseSpeed * (time - times.accelerationEnd_s);
elseif time < times.decelerationEnd_s
    progress = (time - times.decelerationStart_s) / rampDuration;
    [ramp, rampSlope] = evtol.math.smoothStep(progress);
    speed = cruiseSpeed * (1 - ramp);
    acceleration = -cruiseSpeed * rampSlope / rampDuration;
    distance = rampDistance + cruiseSpeed * parameters.mission.cruiseHold_s ...
        + cruiseSpeed * rampDuration * (progress - (progress^3 - 0.5 * progress^4));
else
    speed = 0;
    acceleration = 0;
    distance = 2 * rampDistance + cruiseSpeed * parameters.mission.cruiseHold_s;
end

heading = parameters.mission.heading_rad;
direction = [cos(heading); sin(heading); 0];
reference.positionNed_m = distance * direction + [0; 0; -parameters.mission.altitude_m];
reference.velocityNed_mps = speed * direction;
reference.accelerationNed_mps2 = acceleration * direction;
reference.heading_rad = heading;
reference.forwardSpeed_mps = speed;
end
