function time = missionTimeAtAirspeed(targetAirspeed, phase, p)
%MISSIONTIMEATAIRSPEED Time when the mission reference speed first reaches targetAirspeed
%   during the 'acceleration' or 'deceleration' ramp.
times = p.derived.missionTimes;
fraction = evtol.math.clamp(targetAirspeed / p.mission.cruiseAirspeed_mps, 0, 1);
normalized = fzero(@(x) 3*x^2 - 2*x^3 - fraction, [0, 1]);
switch phase
    case 'acceleration'
        time = times.accelerationStart_s + normalized * times.rampDuration_s;
    case 'deceleration'
        normalized = fzero(@(x) 1 - (3*x^2 - 2*x^3) - fraction, [0, 1]);
        time = times.decelerationStart_s + normalized * times.rampDuration_s;
    otherwise
        error('evtol:invalidPhase', 'phase must be ''acceleration'' or ''deceleration''.');
end
end
