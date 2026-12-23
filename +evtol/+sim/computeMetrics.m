function metrics = computeMetrics(log, crashed, plant, controllerModel)
%COMPUTEMETRICS Pass/fail quantities used by the tests, the studies and the portfolio figures.
altitude = -log.positionNed_m(:, 3);
altitudeReference = -log.positionReferenceNed_m(:, 3);
altitudeError = altitude - altitudeReference;
horizontalError = sqrt(sum((log.positionNed_m(:, 1:2) - log.positionReferenceNed_m(:, 1:2)).^2, 2));
flying = log.airspeed_mps > 5;
stepTime = median(diff(log.time_s));

metrics.crashed = crashed;
metrics.maximumAltitudeDeviation_m = max(abs(altitudeError));
metrics.maximumHorizontalError_m = max(horizontalError);
metrics.maximumAngleOfAttack_rad = max([log.angleOfAttack_rad(flying); -inf]);
metrics.maximumRoll_rad = max(abs(log.euler_rad(:, 1)));
metrics.maximumPitch_rad = max(abs(log.euler_rad(:, 2)));
metrics.saturationTime_s = sum(log.effectorSaturated, 1) * stepTime;
metrics.finalPositionError_m = norm(log.positionNed_m(end, :) - log.positionReferenceNed_m(end, :));
metrics.peakAirspeed_mps = max(log.airspeed_mps);
metrics.allocationNotConvergedSamples = sum(~log.allocationConverged);

onset = plant.failure.onsetTime_s;
if plant.failure.rotorIndex > 0 && isfinite(onset) && any(log.time_s >= onset)
    afterFailure = log.time_s >= onset;
    metrics.altitudeLossAfterFailure_m = max(0, -min(altitudeError(afterFailure)));
    metrics.maximumAttitudeExcursionAfterFailure_rad = ...
        max(max(abs(log.euler_rad(afterFailure, 1:2) - log.eulerReference_rad(afterFailure, 1:2))));
else
    metrics.altitudeLossAfterFailure_m = 0;
    metrics.maximumAttitudeExcursionAfterFailure_rad = 0;
end
finalSpeed = norm(log.velocityNed_mps(end, :));
metrics.endedInStableHover = ~crashed && finalSpeed < 0.5 && ...
    metrics.finalPositionError_m < controllerModel.control.successFinalPositionError_m;
metrics.completedMission = ~crashed && log.time_s(end) >= controllerModel.derived.duration_s - ...
    2 * stepTime ...
    && metrics.finalPositionError_m < controllerModel.control.successFinalPositionError_m;
end
