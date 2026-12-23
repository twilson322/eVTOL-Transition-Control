function rmsError_deg = rollModelFollowingError(log, parameters, windowStart_s)
%ROLLMODELFOLLOWINGERROR RMS difference (deg) between the simulated roll response and the response
%   the attitude loop was designed to give: phiDDot = Kr * (Kq * (phiReference - phi) - phiDot). Raw
%   tracking error mostly measures the designed lag of the attitude loop, so it barely changes when
%   the loop rate or delay changes. Deviation from the design model isolates what the inner loop
%   actually loses to sampling, delay and model error.
time = log.time_s;
reference = log.eulerReference_rad(:, 1);
measured = log.euler_rad(:, 1);
attitudeGain = parameters.derived.attitudeGain_1ps;
rateGain = parameters.derived.rateGain_1ps;

integrationStep = 1e-3;
ideal = zeros(size(time));
angle = measured(1);
rate = log.bodyRate_radps(1, 1);
ideal(1) = angle;
for k = 2:numel(time)
    substeps = max(1, ceil((time(k) - time(k - 1)) / integrationStep));
    step = (time(k) - time(k - 1)) / substeps;
    for substep = 1:substeps
        acceleration = rateGain * (attitudeGain * (reference(k - 1) - angle) - rate);
        rate = rate + step * acceleration;
        angle = angle + step * rate;
    end
    ideal(k) = angle;
end

window = time >= windowStart_s;
rmsError_deg = rad2deg(sqrt(mean((measured(window) - ideal(window)).^2)));
end
