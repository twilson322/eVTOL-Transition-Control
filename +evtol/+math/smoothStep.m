function [value, slope, curvature] = smoothStep(normalizedTime)
%SMOOTHSTEP Cubic ramp from 0 to 1 with zero slope at both ends, plus its derivatives.
x = min(max(normalizedTime, 0), 1);
value = 3*x.^2 - 2*x.^3;
slope = 6*x.*(1 - x) .* (normalizedTime > 0 & normalizedTime < 1);
curvature = (6 - 12*x) .* (normalizedTime > 0 & normalizedTime < 1);
end
