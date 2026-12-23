function reference = attitudeSineReference(time, parameters, axisIndex, amplitude_rad, ...
    frequency_radps)
%ATTITUDESINEREFERENCE Hover position hold with a sinusoidal attitude offset on one axis.
reference = evtol.guidance.missionReference(0, parameters);
offset = zeros(3, 1);
offset(axisIndex) = amplitude_rad * sin(frequency_radps * time);
reference.attitudeOffset_rad = offset;
end
