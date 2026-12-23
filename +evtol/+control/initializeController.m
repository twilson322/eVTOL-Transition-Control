function controller = initializeController(measurement, initialEffector, parameters)
%INITIALIZECONTROLLER Controller memory: INDI filters, outer-loop integrators, failure detector,
%delay line.
rotorCount = parameters.derived.rotorCount;
controller.stepCount = 0;
controller.gyroFilter = [measurement.gyro_radps'; zeros(1, 3)];
controller.specificForceFilter = [measurement.specificForce_mps2'; zeros(1, 3)];
controller.effectorFilter = [initialEffector(:)'; zeros(1, numel(initialEffector))];
controller.warmStart = zeros(numel(initialEffector), 1);
controller.lastEffectorCommand = initialEffector(:);

[roll, pitch, yaw] = evtol.math.quaternionToEuler(measurement.quaternion);
controller.quaternionReference = evtol.math.eulerToQuaternion(0, pitch, yaw);
controller.specificForceCommandBody = measurement.specificForce_mps2([1, 3]);
controller.tiltCommand = measurement.tilt_rad;
controller.positionErrorIntegral = zeros(3, 1);
controller.pitchTrimCorrection = 0;
controller.unachievedVerticalSpecificForce = 0;

controller.motorModelSpeed = measurement.rotorSpeed_radps;
controller.residualPersistence_s = zeros(1, rotorCount);
controller.detectedFailure = false(1, rotorCount);
controller.detectionTime_s = nan(1, rotorCount);
controller.abortActive = false;
controller.activeReference = [];
controller.abortState = struct('time_s', nan, 'heading_rad', 0, 'positionNed_m', zeros(3, 1), ...
    'forwardSpeed_mps', 0);

initialCommand.rotorSpeed_radps = measurement.rotorSpeed_radps;
initialCommand.surface_rad = measurement.surface_rad;
initialCommand.tilt_rad = measurement.tilt_rad;
controller.delayLine = repmat(initialCommand, 1, parameters.control.computationDelay_samples + 1);
end
