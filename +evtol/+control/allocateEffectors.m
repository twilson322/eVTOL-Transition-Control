function [effectorCommand, achievedPseudoControl, warmStart, ...
    converged] = allocateEffectors(effectiveness, pseudoControlDemand, ...
    effectorReference, lowerBound, upperBound, preferredEffector, preferenceWeights, warmStart, ...
        parameters)
%ALLOCATEEFFECTORS Weighted least-squares control allocation within effector limits. Solves for the
%   change du from effectorReference that minimizes ||Wv (B du - demand)||^2 + gamma ||Wu
%   (effectorReference + du - preferred)||^2 + lambda ||Wu du||^2. Attitude rows carry the largest
%   weights, so under saturation the vehicle keeps attitude first. The lambda term makes the
%   solution unique and continuous: without it, effector combinations that cancel each other (rudder
%   against differential tilting-rotor thrust in cruise) leave a nearly flat valley, and the command
%   hops between its corners faster than slow and fast actuators can follow.
pseudoControlWeights = diag(parameters.control.pseudoControlWeights);
preferenceRoot = sqrt(parameters.control.effectorPreferenceWeight);
changeRoot = sqrt(parameters.control.effectorChangeWeight);
effectorWeights = diag(preferenceWeights);
effectorCount = size(effectiveness, 2);

stackedMatrix = [pseudoControlWeights * effectiveness;
    preferenceRoot * effectorWeights;
    changeRoot * effectorWeights];
stackedTarget = [pseudoControlWeights * pseudoControlDemand;
                 preferenceRoot * effectorWeights * (preferredEffector - effectorReference);
                 zeros(effectorCount, 1)];
incrementLower = lowerBound - effectorReference;
incrementUpper = upperBound - effectorReference;
[increment, ~, converged] = evtol.control.solveBoundedLeastSquares(stackedMatrix, stackedTarget, ...
    incrementLower, incrementUpper, warmStart);

warmStart = increment;
effectorCommand = effectorReference + increment;
achievedPseudoControl = effectiveness * increment;
end
