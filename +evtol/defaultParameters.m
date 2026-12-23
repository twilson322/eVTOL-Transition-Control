function parameters = defaultParameters()
%DEFAULTPARAMETERS Every tunable value of the eVTOL simulation, in SI units.
%   Field names carry their unit as a suffix. Nothing numeric is fixed elsewhere.

parameters.environment.gravity_mps2 = 9.81;
parameters.environment.airDensity_kgpm3 = 1.225;
parameters.environment.meanWindNed_mps = [0; 0; 0];
parameters.environment.turbulenceIntensity_mps = 0;
parameters.environment.turbulenceScaleLength_m = 200;

parameters.vehicle.mass_kg = 25;
parameters.vehicle.inertia_kgm2 = diag([2.0, 2.5, 4.0]);
parameters.vehicle.centerOfGravityOffsetBody_m = [0; 0; 0];
parameters.vehicle.fuselageDragArea_m2 = 0.04;

parameters.wing.area_m2 = 1.0;
parameters.wing.span_m = 3.0;
parameters.wing.meanChord_m = 0.33;
parameters.wing.oswaldEfficiency = 0.9;
parameters.wing.stallAngle_rad = 0.47;
parameters.wing.stallBlendSharpness = 50;
parameters.wing.flatPlatePitchSlope = -0.5;
parameters.wing.minimumAirspeedForRateTerms_mps = 1.0;
parameters.wing.coefficientScale = 1.0;
parameters.wing.coefficients = struct( ...
    'liftAtZeroAlpha', 0.23, 'liftSlope', 5.61, 'liftPitchRate', 7.95, 'liftElevator', 0.13, ...
    'parasiteDrag', 0.043, ...
    'pitchAtZeroAlpha', 0.0135, 'pitchSlope', -2.74, 'pitchPitchRate', -38.21, 'pitchElevator', ...
        -0.99, ...
    'sideSideslip', -0.98, 'sideRollRate', 0, 'sideYawRate', 0, 'sideAileron', 0.075, ...
        'sideRudder', 0.19, ...
    'rollSideslip', -0.13, 'rollRollRate', -0.51, 'rollYawRate', 0.25, 'rollAileron', 0.17, ...
        'rollRudder', 0.0024, ...
    'yawSideslip', 0.073, 'yawRollRate', -0.069, 'yawYawRate', -0.095, 'yawAileron', -0.011, ...
        'yawRudder', -0.069);

parameters.rotors.positionBody_m = [ 0.65,  0.65, -0.65, -0.65, 0.00,  0.00;
                            -0.75,  0.75, -0.75,  0.75, -1.20, 1.20;
                            -0.10, -0.10, -0.10, -0.10,  0.00, 0.00];
parameters.rotors.isTilting = logical([0, 0, 0, 0, 1, 1]);
parameters.rotors.spinDirection = [1, -1, 1, -1, 1, -1];
% Lateral cant of each lift rotor, signed so its thrust yaw moment adds to its reaction torque
% (evtol.analysis.alignedCantAngles). 8 deg was chosen from the layout study in
% scripts/runStudy('layout').
parameters.rotors.cantAngle_rad = deg2rad(8) * [1, -1, -1, 1, 0, 0];
parameters.rotors.thrustCoefficient_Npradps2 = 2.22e-4;
parameters.rotors.torqueToThrustRatio_m = 0.016;
parameters.rotors.axialInflowCoefficient_Nprad = 2.2e-3;
parameters.rotors.inPlaneDragCoefficient_Nprad = 1.0e-3;
parameters.rotors.diskRadius_m = 0.23;
parameters.rotors.speedMinimum_radps = [0, 0, 0, 0, 50, 50];
parameters.rotors.speedMaximum_radps = 600 * ones(1, 6);
parameters.rotors.motorTimeConstant_s = 0.05;
parameters.rotors.failedSpinDownTimeConstant_s = 0.1;
parameters.rotors.thrustScale = ones(1, 6);

parameters.surfaces.deflectionLimit_rad = deg2rad([25, 25, 25]);
parameters.surfaces.rateLimit_radps = deg2rad([120, 120, 120]);
parameters.surfaces.timeConstant_s = 0.03;

parameters.tilt.angleLimits_rad = deg2rad([0, 90]);
parameters.tilt.rateLimit_radps = deg2rad(30);
parameters.tilt.timeConstant_s = 0.1;

parameters.sensors.randomSeed = 1;
parameters.sensors.enableNoise = true;
parameters.sensors.gyroNoiseDensity_radpspsqrtHz = 1.7e-4;
parameters.sensors.accelerometerNoiseDensity_mps2psqrtHz = 2.0e-3;
parameters.sensors.attitudeNoise_rad = deg2rad(0.1);
parameters.sensors.attitudeErrorCorrelationTime_s = 0.5;
parameters.sensors.velocityNoise_mps = 0.05;
parameters.sensors.positionNoise_m = 0.05;
parameters.sensors.navigationRate_Hz = 50;
parameters.sensors.rotorSpeedNoise_radps = 2.0;
parameters.sensors.airVelocityNoise_mps = 0.3;

parameters.control.type = 'indi';
parameters.control.innerLoopRate_Hz = 500;
parameters.control.outerLoopRate_Hz = 100;
parameters.control.computationDelay_samples = 1;
parameters.control.indiFilterCutoff_radps = 40;
parameters.control.indiFilterDamping = 0.7071;
parameters.control.attitudeNaturalFrequency_radps = 8;
parameters.control.attitudeDamping = 0.8;
parameters.control.yawNaturalFrequency_radps = 3;
parameters.control.positionNaturalFrequency_radps = 1.0;
parameters.control.positionDamping = 0.9;
parameters.control.positionIntegralGain_1ps3 = 0.05;
parameters.control.positionErrorIntegralLimit_meterSeconds = 20;
parameters.control.maximumHorizontalAcceleration_mps2 = 3.0;
parameters.control.maximumVerticalAcceleration_mps2 = 3.0;
% [fx fz parameters q r]. Yaw is weighted no higher than vertical force because after a rotor loss
% yaw is the axis to give up (heading drift is survivable, sinking is not). fz must not dominate fx,
% or near 90 deg tilt the allocator trades propulsion for the small vertical component of the
% tilting rotors.
parameters.control.pseudoControlWeights = [1, 3, 30, 30, 3];
parameters.control.effectorPreferenceWeight = 1e-3;
parameters.control.effectorChangeWeight = 0.1;
parameters.control.liftRotorPreferenceStartAirspeed_mps = 12;
parameters.control.liftRotorPreferenceGain_pmps = 1.0;
parameters.control.rollLimit_rad = deg2rad(35);
parameters.control.pitchLimits_rad = deg2rad([-25, 20]);
parameters.control.maximumAngleOfAttack_rad = deg2rad(14);
parameters.control.maximumLoadFactor = 2.5;
parameters.control.liftTrimMinimumDynamicPressure_Pa = 60;
parameters.control.liftTrimTimeConstant_s = 1.0;
parameters.control.liftTrimCorrectionLimit_rad = deg2rad(8);
parameters.control.liftSharingGain = 1.0;
parameters.control.tiltingThrustShareForAcceleration = 0.5;
parameters.control.failureResidualThreshold_radps = 80;
parameters.control.failureDetectionDelay_s = 0.1;
parameters.control.successFinalPositionError_m = 5;
parameters.control.abortTransitionOnFailure = true;
parameters.control.abortDeceleration_mps2 = 1.5;
% Above this dynamic pressure the wing carries the weight, so the outer loop no longer pitches the
% nose down to borrow forward force from the lift rotors: it gives up airspeed instead of height.
parameters.control.forwardCapacityPitchFadeDynamicPressure_Pa = 150;
parameters.control.releaseHeadingOnFailure = true;

parameters.mission.altitude_m = 50;
parameters.mission.heading_rad = 0;
parameters.mission.cruiseAirspeed_mps = 26;
parameters.mission.maximumAcceleration_mps2 = 1.5;
parameters.mission.initialHover_s = 5;
parameters.mission.cruiseHold_s = 15;
parameters.mission.finalHover_s = 8;

parameters.failure.rotorIndex = 0;
parameters.failure.onsetTime_s = inf;
parameters.failure.mode = 'stopped';
parameters.failure.remainingEffectiveness = 0.5;

parameters.simulation.plantSubsteps = 1;
parameters.simulation.logDecimation = 5;
parameters.simulation.duration_s = [];

parameters.schedule.airspeed_mps = [0, 30];
parameters.schedule.tilt_rad = [0, pi/2];
parameters.schedule.pitch_rad = [0, 0];

parameters.studies.failureObservationWindow_s = 12;
parameters.studies.hoverFailureTime_s = 3;
parameters.studies.cruiseFailureDelay_s = 3;
parameters.studies.inertiaErrorScale = 1.3;
parameters.studies.centerOfGravityError_m = 0.05;
parameters.studies.thrustErrorScale = 0.9;
parameters.studies.doubletAmplitude_deg = 10;
parameters.studies.doubletStart_s = 1;
parameters.studies.doubletHalfPeriod_s = 1.5;
parameters.studies.doubletDuration_s = 6;
parameters.studies.innerLoopRates_Hz = [50, 100, 200, 250, 500, 1000];
parameters.studies.maximumPlantStep_s = 0.002;
parameters.studies.computationDelays_samples = [0, 1, 2, 4, 6, 8, 12];
parameters.studies.bandwidthFrequencies_radps = logspace(0, log10(30), 12);
parameters.studies.layoutTiltingRotorPositions_m = -0.10:0.05:0.30;
parameters.studies.layoutCantMagnitudes_rad = deg2rad(0:2:16);
parameters.studies.bandwidthAmplitude_deg = 2;
parameters.studies.monteCarloBaseSeed = 1000;
parameters.studies.monteCarloTailAfterTransition_s = 8;
parameters.studies.monteCarloAltitudeLossLimit_m = 10;
parameters.studies.monteCarloSpread = struct('massFraction', 0.10, 'inertiaFraction', 0.20, ...
    'centerOfGravityShift_m', 0.03, ...
    'wingCoefficientFraction', 0.20, 'rotorThrustFraction', 0.05, 'maximumTurbulence_mps', 1.5);

parameters.trim.airspeedGrid_mps = 0:1:32;
parameters.trim.tiltGrid_rad = deg2rad(0:5:90);
parameters.trim.pitchGrid_rad = deg2rad(-10:1:16);
parameters.trim.residualTolerance = 1e-3;
parameters.trim.regularizationWeight = 1e-7;
parameters.trim.scheduleSmoothingWindow = 5;
parameters.trim.bankLimit_rad = deg2rad(5);
end
