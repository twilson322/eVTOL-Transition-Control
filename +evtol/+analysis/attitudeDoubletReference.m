function reference = attitudeDoubletReference(time, parameters, axisIndex, amplitude_rad, ...
    startTime_s, halfPeriod_s)
%ATTITUDEDOUBLETREFERENCE Hover position hold with a +/- attitude doublet added on one axis.
reference = evtol.guidance.missionReference(0, parameters);
offset = zeros(3, 1);
if time >= startTime_s && time < startTime_s + halfPeriod_s
    offset(axisIndex) = amplitude_rad;
elseif time >= startTime_s + halfPeriod_s && time < startTime_s + 2 * halfPeriod_s
    offset(axisIndex) = -amplitude_rad;
end
reference.attitudeOffset_rad = offset;
end
