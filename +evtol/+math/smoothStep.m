function [value, slope, curvature] = smoothStep(normalizedTime)
%SMOOTHSTEP Cubic ramp from 0 to 1 with zero slope at both ends, plus its derivatives.
progress = min(max(normalizedTime, 0), 1);
value = 3*progress.^2 - 2*progress.^3;
slope = 6*progress.*(1 - progress) .* (normalizedTime > 0 & normalizedTime < 1);
curvature = (6 - 12*progress) .* (normalizedTime > 0 & normalizedTime < 1);
end
