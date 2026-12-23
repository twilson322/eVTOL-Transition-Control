function corridor = computeTransitionCorridor(p)
%COMPUTETRANSITIONCORRIDOR Trim feasibility over airspeed x tilt x pitch, and the minimum-power schedule.
%   A (airspeed, tilt) cell is feasible when some pitch inside the pitch and angle-of-attack limits trims it.
airspeeds = p.trim.airspeedGrid_mps;
tilts = p.trim.tiltGrid_rad;
pitches = p.trim.pitchGrid_rad;
pitchAllowed = pitches >= p.control.pitchLimits_rad(1) & pitches <= p.control.pitchLimits_rad(2) ...
    & pitches <= p.control.maximumAngleOfAttack_rad;

feasible = false(numel(airspeeds), numel(tilts));
bestPower = inf(numel(airspeeds), numel(tilts));
bestPitch = nan(numel(airspeeds), numel(tilts));
pitchRangeLow = nan(numel(airspeeds), numel(tilts));
pitchRangeHigh = nan(numel(airspeeds), numel(tilts));
for airspeedIndex = 1:numel(airspeeds)
    for tiltIndex = 1:numel(tilts)
        for pitchIndex = find(pitchAllowed)
            trim = evtol.trim.solveTrim(airspeeds(airspeedIndex), pitches(pitchIndex), tilts(tiltIndex), p);
            if ~trim.isFeasible
                continue
            end
            feasible(airspeedIndex, tiltIndex) = true;
            pitchRangeLow(airspeedIndex, tiltIndex) = min(pitchRangeLow(airspeedIndex, tiltIndex), pitches(pitchIndex));
            pitchRangeHigh(airspeedIndex, tiltIndex) = max(pitchRangeHigh(airspeedIndex, tiltIndex), pitches(pitchIndex));
            if trim.inducedPower_W < bestPower(airspeedIndex, tiltIndex)
                bestPower(airspeedIndex, tiltIndex) = trim.inducedPower_W;
                bestPitch(airspeedIndex, tiltIndex) = pitches(pitchIndex);
            end
        end
    end
end

scheduleTilt = nan(1, numel(airspeeds));
schedulePitch = nan(1, numel(airspeeds));
schedulePower = nan(1, numel(airspeeds));
for airspeedIndex = 1:numel(airspeeds)
    [power, tiltIndex] = min(bestPower(airspeedIndex, :));
    if isfinite(power)
        scheduleTilt(airspeedIndex) = tilts(tiltIndex);
        schedulePitch(airspeedIndex) = bestPitch(airspeedIndex, tiltIndex);
        schedulePower(airspeedIndex) = power;
    end
end

corridor.airspeed_mps = airspeeds;
corridor.tilt_rad = tilts;
corridor.feasible = feasible;
corridor.minimumPower_W = bestPower;
corridor.bestPitch_rad = bestPitch;
corridor.pitchRangeLow_rad = pitchRangeLow;
corridor.pitchRangeHigh_rad = pitchRangeHigh;
corridor.scheduleTilt_rad = scheduleTilt;
corridor.schedulePitch_rad = schedulePitch;
corridor.schedulePower_W = schedulePower;
end
