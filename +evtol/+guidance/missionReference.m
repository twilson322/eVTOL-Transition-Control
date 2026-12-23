function reference = missionReference(time, p)
%MISSIONREFERENCE Smooth hover-to-cruise-to-hover reference along a fixed heading at constant altitude.
%   Speed ramps use a cubic smooth step, so acceleration starts and ends at zero.
times = p.derived.missionTimes;
cruiseSpeed = p.mission.cruiseAirspeed_mps;
rampDuration = times.rampDuration_s;
rampDistance = 0.5 * cruiseSpeed * rampDuration;

if time < times.accelerationStart_s
    distance = 0; speed = 0; acceleration = 0;
elseif time < times.accelerationEnd_s
    x = (time - times.accelerationStart_s) / rampDuration;
    [ramp, rampSlope] = evtol.math.smoothStep(x);
    speed = cruiseSpeed * ramp;
    acceleration = cruiseSpeed * rampSlope / rampDuration;
    distance = cruiseSpeed * rampDuration * (x^3 - 0.5 * x^4);
elseif time < times.decelerationStart_s
    speed = cruiseSpeed; acceleration = 0;
    distance = rampDistance + cruiseSpeed * (time - times.accelerationEnd_s);
elseif time < times.decelerationEnd_s
    x = (time - times.decelerationStart_s) / rampDuration;
    [ramp, rampSlope] = evtol.math.smoothStep(x);
    speed = cruiseSpeed * (1 - ramp);
    acceleration = -cruiseSpeed * rampSlope / rampDuration;
    distance = rampDistance + cruiseSpeed * p.mission.cruiseHold_s ...
        + cruiseSpeed * rampDuration * (x - (x^3 - 0.5 * x^4));
else
    speed = 0; acceleration = 0;
    distance = 2 * rampDistance + cruiseSpeed * p.mission.cruiseHold_s;
end

heading = p.mission.heading_rad;
direction = [cos(heading); sin(heading); 0];
reference.positionNed_m = distance * direction + [0; 0; -p.mission.altitude_m];
reference.velocityNed_mps = speed * direction;
reference.accelerationNed_mps2 = acceleration * direction;
reference.heading_rad = heading;
reference.forwardSpeed_mps = speed;
end
