function measurement = sampleSensors(state, specificForceBody, windNed, previous, stepCount, p)
%SAMPLESENSORS Noisy IMU, attitude, navigation, air-data and actuator telemetry measurements.
index = p.derived.stateIndex;
noiseOn = p.sensors.enableNoise;
sampleRateRoot = sqrt(p.control.innerLoopRate_Hz);
quaternion = state(index.quaternion);
rotationBodyToWorld = evtol.math.quaternionToRotationMatrix(quaternion);

measurement.gyro_radps = state(index.bodyRate) + noiseOn * p.sensors.gyroNoiseDensity_radpspsqrtHz * sampleRateRoot * randn(3, 1);
measurement.specificForce_mps2 = specificForceBody + noiseOn * p.sensors.accelerometerNoiseDensity_mps2psqrtHz * sampleRateRoot * randn(3, 1);

% Estimator attitude error wanders slowly (it is integrated gyro corrected at low bandwidth), so it is
% modelled as a first-order Gauss-Markov process rather than white noise.
attitudeErrorStd = noiseOn * p.sensors.attitudeNoise_rad;
if isempty(previous)
    measurement.attitudeError_rad = attitudeErrorStd * randn(3, 1);
else
    decay = p.derived.attitudeErrorDecay;
    measurement.attitudeError_rad = decay * previous.attitudeError_rad + attitudeErrorStd * sqrt(1 - decay^2) * randn(3, 1);
end
measurement.quaternion = evtol.math.quaternionMultiply(quaternion, [1; 0.5 * measurement.attitudeError_rad]);
measurement.quaternion = measurement.quaternion / norm(measurement.quaternion);

if isempty(previous) || mod(stepCount, p.derived.navigationEveryNSteps) == 0
    measurement.positionNed_m = state(index.position) + noiseOn * p.sensors.positionNoise_m * randn(3, 1);
    measurement.velocityNed_mps = state(index.velocity) + noiseOn * p.sensors.velocityNoise_mps * randn(3, 1);
else
    measurement.positionNed_m = previous.positionNed_m;
    measurement.velocityNed_mps = previous.velocityNed_mps;
end

measurement.velocityAirBody_mps = rotationBodyToWorld' * (state(index.velocity) - windNed) ...
    + noiseOn * p.sensors.airVelocityNoise_mps * randn(3, 1);
measurement.rotorSpeed_radps = state(index.rotorSpeed)' + noiseOn * p.sensors.rotorSpeedNoise_radps * randn(1, p.derived.rotorCount);
measurement.surface_rad = state(index.surface)';
measurement.tilt_rad = state(index.tilt);
end
