function time = missionTimeAtAirspeed(targetAirspeed, phase, parameters)
%MISSIONTIMEATAIRSPEED Time when the mission reference speed first reaches targetAirspeed
%   during the 'acceleration' or 'deceleration' ramp.
times = parameters.derived.missionTimes;
fraction = evtol.math.clamp(targetAirspeed / parameters.mission.cruiseAirspeed_mps, 0, 1);
normalized = fzero(@(progress) 3*progress^2 - 2*progress^3 - fraction, [0, 1]);
switch phase
    case 'acceleration'
        time = times.accelerationStart_s + normalized * times.rampDuration_s;
    case 'deceleration'
        normalized = fzero(@(progress) 1 - (3*progress^2 - 2*progress^3) - fraction, [0, 1]);
        time = times.decelerationStart_s + normalized * times.rampDuration_s;
    otherwise
        error('evtol:invalidPhase', 'phase must be ''acceleration'' or ''deceleration''.');
end
end
