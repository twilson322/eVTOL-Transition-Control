function times = missionPhaseTimes(mission)
%MISSIONPHASETIMES Start and end times of hover, acceleration, cruise, deceleration and final hover.
rampDuration = 1.5 * mission.cruiseAirspeed_mps / mission.maximumAcceleration_mps2;
times.rampDuration_s = rampDuration;
times.accelerationStart_s = mission.initialHover_s;
times.accelerationEnd_s = times.accelerationStart_s + rampDuration;
times.decelerationStart_s = times.accelerationEnd_s + mission.cruiseHold_s;
times.decelerationEnd_s = times.decelerationStart_s + rampDuration;
times.end_s = times.decelerationEnd_s + mission.finalHover_s;
end
