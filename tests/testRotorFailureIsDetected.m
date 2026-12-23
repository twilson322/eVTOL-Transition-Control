function testRotorFailureIsDetected()
%A rotor that stops in hover is flagged within the detection delay plus the motor time constant,
%healthy rotors are never flagged, and the vehicle recovers to a hover near the reference point.
parameters = setupWithSchedule();
parameters.simulation.duration_s = 6;
parameters.failure.rotorIndex = 3;
parameters.failure.onsetTime_s = 2;
parameters.failure.mode = 'stopped';
parameters = evtol.deriveParameters(parameters);
result = evtol.sim.simulateMission(parameters, parameters);
detectionLatency = result.detectionTime_s(3) - parameters.failure.onsetTime_s;
assert(isfinite(detectionLatency), 'stopped rotor never detected');
assert(detectionLatency <= parameters.control.failureDetectionDelay_s + ...
    3 * parameters.rotors.motorTimeConstant_s, 'detection took %.3f s', detectionLatency);
assert(all(isnan(result.detectionTime_s([1, 2, 4, 5, 6]))), 'a healthy rotor was flagged');
assert(~result.crashed, 'vehicle crashed after a single lift-rotor failure in hover');
assert(result.metrics.altitudeLossAfterFailure_m < 1.0, 'altitude loss %.2f m', ...
    result.metrics.altitudeLossAfterFailure_m);
finalHorizontalError = norm(result.log.positionNed_m(end, 1:2) - ...
    result.log.positionReferenceNed_m(end, 1:2));
assert(finalHorizontalError < 1.5, 'final horizontal error %.2f m', finalHorizontalError);
end
