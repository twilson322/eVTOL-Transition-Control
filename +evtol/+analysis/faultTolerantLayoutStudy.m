function study = faultTolerantLayoutStudy(parameters, tiltingRotorPositions_m, cantMagnitudes_rad)
%FAULTTOLERANTLAYOUTSTUDY Number of single-rotor failures that still allow a trimmed hover, over the
%   fore-aft position of the tilting rotors and the lift-rotor cant angle. For each layout every
%   balanced spin-direction pattern is tried. The best pattern survives the most failures; ties go
%   to the pattern with the most nominal hover yaw authority, because trim feasibility alone says
%   nothing about how much control margin is left.
rotorCount = parameters.derived.rotorCount;
patternCount = 2^rotorCount;
allPatterns = zeros(patternCount, rotorCount);
for patternIndex = 0:patternCount - 1
    allPatterns(patternIndex + 1, :) = 2 * bitget(patternIndex, 1:rotorCount) - 1;
end
patterns = allPatterns(sum(allPatterns, 2) == 0, :);

survivableCount = zeros(numel(tiltingRotorPositions_m), numel(cantMagnitudes_rad));
bestPattern = zeros(numel(tiltingRotorPositions_m), numel(cantMagnitudes_rad), rotorCount);
yawAuthority_radps2 = zeros(numel(tiltingRotorPositions_m), numel(cantMagnitudes_rad));
for positionIndex = 1:numel(tiltingRotorPositions_m)
    for cantIndex = 1:numel(cantMagnitudes_rad)
        for patternIndex = 1:size(patterns, 1)
            candidate = parameters;
            candidate.rotors.positionBody_m(1, ...
                parameters.rotors.isTilting) = tiltingRotorPositions_m(positionIndex);
            candidate.rotors.spinDirection = patterns(patternIndex, :);
            candidate.rotors.cantAngle_rad = ...
                evtol.analysis.alignedCantAngles(cantMagnitudes_rad(cantIndex), candidate);
            candidate = evtol.deriveParameters(candidate);
            nominalTrim = evtol.trim.solveTrim(0, 0, 0, candidate);
            if ~nominalTrim.isFeasible
                continue
            end
            survivors = 0;
            for failedRotor = 1:rotorCount
                disabled = false(1, rotorCount);
                disabled(failedRotor) = true;
                failureTrim = evtol.trim.solveTrim(0, 0, 0, candidate, disabled);
                survivors = survivors + failureTrim.isFeasible;
            end
            if survivors < survivableCount(positionIndex, cantIndex)
                continue
            end
            yawAuthority = evtol.analysis.hoverYawAuthority(candidate);
            if survivors > survivableCount(positionIndex, cantIndex) || ...
                yawAuthority > yawAuthority_radps2(positionIndex, cantIndex)
                survivableCount(positionIndex, cantIndex) = survivors;
                yawAuthority_radps2(positionIndex, cantIndex) = yawAuthority;
                bestPattern(positionIndex, cantIndex, :) = patterns(patternIndex, :);
            end
        end
    end
end
study.tiltingRotorPositions_m = tiltingRotorPositions_m;
study.cantMagnitudes_rad = cantMagnitudes_rad;
study.survivableCount = survivableCount;
study.bestPattern = bestPattern;
study.yawAuthority_radps2 = yawAuthority_radps2;
end
