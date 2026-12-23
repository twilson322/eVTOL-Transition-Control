function [bandwidth_radps, phaseDelay_s, details] = bandwidthAndPhaseDelay(frequency_radps, ...
    gain, phase_deg)
%BANDWIDTHANDPHASEDELAY Handling-qualities bandwidth and phase delay from an attitude frequency
%   response. Phase bandwidth is where phase reaches -135 deg. Gain bandwidth is where gain is 6 dB
%   above its value at the -180 deg crossover. Bandwidth is the smaller of the two. Phase delay uses
%   the phase at twice the -180 deg crossover frequency.
phase_deg = unwrapDegrees(phase_deg(:));
frequency_radps = frequency_radps(:);
gainDb = 20 * log10(gain(:));
phaseBandwidth = crossingFrequency(frequency_radps, phase_deg, -135);
crossover180 = crossingFrequency(frequency_radps, phase_deg, -180);
if isnan(crossover180)
    gainBandwidth = inf;
    phaseDelay_s = nan;
else
    gainAt180 = interp1(log(frequency_radps), gainDb, log(crossover180));
    gainBandwidth = crossingFrequency(frequency_radps, gainDb, gainAt180 + 6, 'falling');
    if isnan(gainBandwidth); gainBandwidth = inf; end
    phaseAtDouble = interp1(log(frequency_radps), phase_deg, log(2 * crossover180), 'linear', ...
        'extrap');
    phaseDelay_s = -(phaseAtDouble + 180) / (rad2deg(1) * 2 * crossover180);
end
bandwidth_radps = min(phaseBandwidth, gainBandwidth);
details.phaseBandwidth_radps = phaseBandwidth;
details.gainBandwidth_radps = gainBandwidth;
details.crossover180_radps = crossover180;
end

function unwrapped = unwrapDegrees(phase_deg)
unwrapped = rad2deg(unwrap(deg2rad(phase_deg)));
if unwrapped(1) > 90
    unwrapped = unwrapped - 360;
end
end

function crossing = crossingFrequency(frequency, values, level, direction)
if nargin < 4
    direction = 'falling';
end
crossing = nan;
for valueIndex = 1:numel(values) - 1
    goesDown = values(valueIndex) >= level && values(valueIndex + 1) < level;
    goesUp = values(valueIndex) <= level && values(valueIndex + 1) > level;
    if (strcmp(direction, 'falling') && goesDown) || (strcmp(direction, 'rising') && goesUp)
        fraction = (level - values(valueIndex)) / (values(valueIndex + 1) - values(valueIndex));
        crossing = exp(log(frequency(valueIndex)) + ...
            fraction * (log(frequency(valueIndex + 1)) - log(frequency(valueIndex))));
        return
    end
end
end
