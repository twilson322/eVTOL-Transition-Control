function [state, hoverTrim] = initialHoverState(p)
%INITIALHOVERSTATE Level hover at the mission altitude with rotors at their trimmed speeds.
hoverTrim = evtol.trim.solveTrim(0, 0, 0, p);
if ~hoverTrim.isFeasible
    error('evtol:hoverInfeasible', 'The vehicle cannot hover with these parameters (residual %.3g).', hoverTrim.residualNorm);
end
index = p.derived.stateIndex;
state = zeros(p.derived.stateCount, 1);
state(index.position) = [0; 0; -p.mission.altitude_m];
state(index.quaternion) = evtol.math.eulerToQuaternion(0, 0, p.mission.heading_rad);
state(index.rotorSpeed) = hoverTrim.rotorSpeed_radps;
state(index.surface) = hoverTrim.surface_rad;
state(index.tilt) = 0;
end
