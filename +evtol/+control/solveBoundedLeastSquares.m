function [solution, iterationCount, converged] = solveBoundedLeastSquares(matrix, target, lower, ...
    upper, initialGuess, maxIterations)
%SOLVEBOUNDEDLEASTSQUARES Minimizes ||matrix*x - target||^2 subject to lower <= x <= upper.
%   Primal active-set method (Nocedal and Wright, Algorithm 16.3, specialized to box bounds).
%   matrix must have full column rank on any free subset, which the allocation guarantees by
%   stacking a small regularization block under the pseudo-control rows.
if nargin < 6
    maxIterations = 100;
end
lower = lower(:);
upper = upper(:);
if any(lower > upper)
    error('evtol:invalidBounds', 'Every lower bound must be at or below its upper bound.');
end
if nargin < 5 || isempty(initialGuess)
    initialGuess = zeros(size(lower));
end

solution = min(max(initialGuess(:), lower), upper);
boundTolerance = 1e-12 * max(1, max(abs([lower; upper])));
atLower = solution <= lower + boundTolerance;
atUpper = ~atLower & solution >= upper - boundTolerance;
fixedVariable = upper - lower <= boundTolerance;
gradientTolerance = 1e-10 * max(1, norm(matrix' * target));

converged = false;
for iterationCount = 1:maxIterations
    free = ~(atLower | atUpper);
    clamped = ~free;
    residualTarget = target - matrix(:, clamped) * solution(clamped);
    freeOptimum = matrix(:, free) \ residualTarget;
    freeLower = lower(free);
    freeUpper = upper(free);

    if all(freeOptimum >= freeLower - boundTolerance & freeOptimum <= freeUpper + boundTolerance)
        solution(free) = min(max(freeOptimum, freeLower), freeUpper);
        gradient = matrix' * (matrix * solution - target);
        wrongAtLower = atLower & ~fixedVariable & gradient < -gradientTolerance;
        wrongAtUpper = atUpper & ~fixedVariable & gradient > gradientTolerance;
        violation = abs(gradient) .* (wrongAtLower | wrongAtUpper);
        [largestViolation, releaseIndex] = max(violation);
        if largestViolation <= 0
            converged = true;
            return
        end
        atLower(releaseIndex) = false;
        atUpper(releaseIndex) = false;
    else
        freeIndices = find(free);
        currentFree = solution(free);
        step = freeOptimum - currentFree;
        stepFraction = ones(size(step));
        movingDown = step < 0;
        movingUp = step > 0;
        stepFraction(movingDown) = (freeLower(movingDown) - currentFree(movingDown)) ./ ...
            step(movingDown);
        stepFraction(movingUp) = (freeUpper(movingUp) - currentFree(movingUp)) ./ step(movingUp);
        [blockingFraction, blockingPosition] = min(stepFraction);
        blockingFraction = max(0, min(1, blockingFraction));
        solution(free) = currentFree + blockingFraction * step;
        blockingIndex = freeIndices(blockingPosition);
        if movingDown(blockingPosition)
            solution(blockingIndex) = lower(blockingIndex);
            atLower(blockingIndex) = true;
        else
            solution(blockingIndex) = upper(blockingIndex);
            atUpper(blockingIndex) = true;
        end
    end
end
end
