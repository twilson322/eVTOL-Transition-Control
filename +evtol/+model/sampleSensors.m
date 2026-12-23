function measurement = sampleSensors(state, specificForceBody, windNed, previous, stepCount, ...
    parameters)
%SAMPLESENSORS Noisy IMU, attitude, navigation, air-data and actuator telemetry measurements.
index = parameters.derived.stateIndex;
noiseOn = parameters.sensors.enableNoise;
sampleRateRoot = sqrt(parameters.control.innerLoopRate_Hz);
quaternion = state(index.quaternion);
rotationBodyToWorld = evtol.math.quaternionToRotationMatrix(quaternion);

measurement.gyro_radps = state(index.bodyRate) + ...
    noiseOn * parameters.sensors.gyroNoiseDensity_radpspsqrtHz * sampleRateRoot * randn(3, 1);
measurement.specificForce_mps2 = specificForceBody + ...
    noiseOn * parameters.sensors.accelerometerNoiseDensity_mps2psqrtHz * sampleRateRoot * ...
    randn(3, 1);

% Estimator attitude error wanders slowly (it is integrated gyro corrected at low bandwidth), so it
% is modelled as a first-order Gauss-Markov process rather than white noise.
attitudeErrorStd = noiseOn * parameters.sensors.attitudeNoise_rad;
if isempty(previous)
    measurement.attitudeError_rad = attitudeErrorStd * randn(3, 1);
else
    decay = parameters.derived.attitudeErrorDecay;
    measurement.attitudeError_rad = decay * previous.attitudeError_rad + ...
        attitudeErrorStd * sqrt(1 - decay^2) * randn(3, 1);
end
measurement.quaternion = evtol.math.quaternionMultiply(quaternion, [1;
    0.5 * measurement.attitudeError_rad]);
measurement.quaternion = measurement.quaternion / norm(measurement.quaternion);

if isempty(previous) || mod(stepCount, parameters.derived.navigationEveryNSteps) == 0
    measurement.positionNed_m = state(index.position) + ...
        noiseOn * parameters.sensors.positionNoise_m * randn(3, 1);
    measurement.velocityNed_mps = state(index.velocity) + ...
        noiseOn * parameters.sensors.velocityNoise_mps * randn(3, 1);
else
    measurement.positionNed_m = previous.positionNed_m;
    measurement.velocityNed_mps = previous.velocityNed_mps;
end

measurement.velocityAirBody_mps = rotationBodyToWorld' * (state(index.velocity) - windNed) ...
    + noiseOn * parameters.sensors.airVelocityNoise_mps * randn(3, 1);
measurement.rotorSpeed_radps = state(index.rotorSpeed)' + ...
    noiseOn * parameters.sensors.rotorSpeedNoise_radps * randn(1, parameters.derived.rotorCount);
measurement.surface_rad = state(index.surface)';
measurement.tilt_rad = state(index.tilt);
end
