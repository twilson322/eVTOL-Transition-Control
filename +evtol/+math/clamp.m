function value = clamp(value, lower, upper)
%CLAMP Elementwise limit of value to [lower, upper].
value = min(max(value, lower), upper);
end
