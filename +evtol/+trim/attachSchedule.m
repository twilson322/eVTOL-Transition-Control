function parameters = attachSchedule(parameters, corridor)
%ATTACHSCHEDULE Stores a monotone, gap-free tilt and pitch schedule from the corridor in the
%parameters.
valid = isfinite(corridor.scheduleTilt_rad);
airspeeds = corridor.airspeed_mps(valid);
tilts = corridor.scheduleTilt_rad(valid);
pitches = corridor.schedulePitch_rad(valid);
for tiltIndex = 2:numel(tilts)
    tilts(tiltIndex) = max(tilts(tiltIndex), tilts(tiltIndex - 1));
end
window = parameters.trim.scheduleSmoothingWindow;
if window > 1
    kernel = ones(1, window) / window;
    padding = floor(window / 2);
    pitches = conv([repmat(pitches(1), 1, padding), pitches, repmat(pitches(end), 1, padding)], ...
        kernel, 'valid');
end
parameters.schedule.airspeed_mps = airspeeds;
parameters.schedule.tilt_rad = tilts;
parameters.schedule.pitch_rad = pitches;
end
