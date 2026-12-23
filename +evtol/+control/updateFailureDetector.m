function controller = updateFailureDetector(controller, appliedCommand, measurement, time, p)
%UPDATEFAILUREDETECTOR Flags a rotor whose measured speed departs from a first-order motor model
%   of its own command for longer than the detection delay. Detection latches.
stepSize = p.derived.innerLoopStep_s;
residual = abs(measurement.rotorSpeed_radps - controller.motorModelSpeed);
exceeding = residual > p.control.failureResidualThreshold_radps & ~controller.detectedFailure;
controller.residualPersistence_s(exceeding) = controller.residualPersistence_s(exceeding) + stepSize;
controller.residualPersistence_s(~exceeding) = 0;
newlyDetected = controller.residualPersistence_s >= p.control.failureDetectionDelay_s & ~controller.detectedFailure;
controller.detectedFailure(newlyDetected) = true;
controller.detectionTime_s(newlyDetected) = time;

speedCommand = min(max(appliedCommand.rotorSpeed_radps, p.rotors.speedMinimum_radps), p.rotors.speedMaximum_radps);
controller.motorModelSpeed = controller.motorModelSpeed + stepSize * (speedCommand - controller.motorModelSpeed) / p.rotors.motorTimeConstant_s;
end
