function [gain, phase_deg] = sineDwellResponse(time, input, output, frequency_radps, settleCycles)
%SINEDWELLRESPONSE Gain and phase of output relative to input at one frequency, by least-squares
%   sinusoid fits over whole cycles after the transient has settled.
period = 2 * pi / frequency_radps;
useSamples = time >= settleCycles * period;
lastWholeCycle = floor((time(end) - settleCycles * period) / period) * period + ...
    settleCycles * period;
useSamples = useSamples & time <= lastWholeCycle;
basis = [sin(frequency_radps * time(useSamples)), cos(frequency_radps * time(useSamples)), ...
    ones(nnz(useSamples), 1)];
inputFit = basis \ input(useSamples);
outputFit = basis \ output(useSamples);
inputPhasor = complex(inputFit(1), inputFit(2));
outputPhasor = complex(outputFit(1), outputFit(2));
ratio = outputPhasor / inputPhasor;
gain = abs(ratio);
phase_deg = rad2deg(angle(ratio));
end
