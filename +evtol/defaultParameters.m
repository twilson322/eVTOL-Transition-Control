function p = defaultParameters()
%DEFAULTPARAMETERS Every tunable value of the eVTOL simulation, in SI units.
%   Field names carry their unit as a suffix. Nothing numeric is fixed elsewhere.

p.environment.gravity_mps2 = 9.81;
p.environment.airDensity_kgpm3 = 1.225;
p.environment.meanWindNed_mps = [0; 0; 0];
p.environment.turbulenceIntensity_mps = 0;
p.environment.turbulenceScaleLength_m = 200;

p.vehicle.mass_kg = 25;
p.vehicle.inertia_kgm2 = diag([2.0, 2.5, 4.0]);
p.vehicle.centerOfGravityOffsetBody_m = [0; 0; 0];
p.vehicle.fuselageDragArea_m2 = 0.04;

p.wing.area_m2 = 1.0;
p.wing.span_m = 3.0;
p.wing.meanChord_m = 0.33;
p.wing.oswaldEfficiency = 0.9;
p.wing.stallAngle_rad = 0.47;
p.wing.stallBlendSharpness = 50;
p.wing.flatPlatePitchSlope = -0.5;
p.wing.minimumAirspeedForRateTerms_mps = 1.0;
p.wing.coefficientScale = 1.0;
p.wing.coefficients = struct( ...
    'liftAtZeroAlpha', 0.23, 'liftSlope', 5.61, 'liftPitchRate', 7.95, 'liftElevator', 0.13, ...
    'parasiteDrag', 0.043, ...
    'pitchAtZeroAlpha', 0.0135, 'pitchSlope', -2.74, 'pitchPitchRate', -38.21, 'pitchElevator', -0.99, ...
    'sideSideslip', -0.98, 'sideRollRate', 0, 'sideYawRate', 0, 'sideAileron', 0.075, 'sideRudder', 0.19, ...
    'rollSideslip', -0.13, 'rollRollRate', -0.51, 'rollYawRate', 0.25, 'rollAileron', 0.17, 'rollRudder', 0.0024, ...
    'yawSideslip', 0.073, 'yawRollRate', -0.069, 'yawYawRate', -0.095, 'yawAileron', -0.011, 'yawRudder', -0.069);

p.rotors.positionBody_m = [ 0.65,  0.65, -0.65, -0.65, 0.00,  0.00;
                            -0.75,  0.75, -0.75,  0.75, -1.20, 1.20;
                            -0.10, -0.10, -0.10, -0.10,  0.00, 0.00];
p.rotors.isTilting = logical([0, 0, 0, 0, 1, 1]);
p.rotors.spinDirection = [1, -1, 1, -1, 1, -1];
% Lateral cant of each lift rotor, signed so its thrust yaw moment adds to its reaction torque
% (evtol.analysis.alignedCantAngles). 8 deg was chosen from the layout study in scripts/runStudy('layout').
p.rotors.cantAngle_rad = deg2rad(8) * [1, -1, -1, 1, 0, 0];
p.rotors.thrustCoefficient_Npradps2 = 2.22e-4;
p.rotors.torqueToThrustRatio_m = 0.016;
p.rotors.axialInflowCoefficient_Nprad = 2.2e-3;
p.rotors.inPlaneDragCoefficient_Nprad = 1.0e-3;
p.rotors.diskRadius_m = 0.23;
p.rotors.speedMinimum_radps = [0, 0, 0, 0, 50, 50];
p.rotors.speedMaximum_radps = 600 * ones(1, 6);
p.rotors.motorTimeConstant_s = 0.05;
p.rotors.failedSpinDownTimeConstant_s = 0.1;
p.rotors.thrustScale = ones(1, 6);

p.surfaces.deflectionLimit_rad = deg2rad([25, 25, 25]);
p.surfaces.rateLimit_radps = deg2rad([120, 120, 120]);
p.surfaces.timeConstant_s = 0.03;

p.tilt.angleLimits_rad = deg2rad([0, 90]);
p.tilt.rateLimit_radps = deg2rad(30);
p.tilt.timeConstant_s = 0.1;

p.sensors.randomSeed = 1;
p.sensors.enableNoise = true;
p.sensors.gyroNoiseDensity_radpspsqrtHz = 1.7e-4;
p.sensors.accelerometerNoiseDensity_mps2psqrtHz = 2.0e-3;
p.sensors.attitudeNoise_rad = deg2rad(0.1);
p.sensors.attitudeErrorCorrelationTime_s = 0.5;
p.sensors.velocityNoise_mps = 0.05;
p.sensors.positionNoise_m = 0.05;
p.sensors.navigationRate_Hz = 50;
p.sensors.rotorSpeedNoise_radps = 2.0;
p.sensors.airVelocityNoise_mps = 0.3;

p.control.type = 'indi';
p.control.innerLoopRate_Hz = 500;
p.control.outerLoopRate_Hz = 100;
p.control.computationDelay_samples = 1;
p.control.indiFilterCutoff_radps = 40;
p.control.indiFilterDamping = 0.7071;
p.control.attitudeNaturalFrequency_radps = 8;
p.control.attitudeDamping = 0.8;
p.control.yawNaturalFrequency_radps = 3;
p.control.positionNaturalFrequency_radps = 1.0;
p.control.positionDamping = 0.9;
p.control.positionIntegralGain_1ps3 = 0.05;
p.control.positionErrorIntegralLimit_meterSeconds = 20;
p.control.maximumHorizontalAcceleration_mps2 = 3.0;
p.control.maximumVerticalAcceleration_mps2 = 3.0;
% [fx fz p q r]. Yaw is weighted no higher than vertical force because after a rotor loss yaw is the
% axis to give up (heading drift is survivable, sinking is not). fz must not dominate fx, or near 90 deg
% tilt the allocator trades propulsion for the small vertical component of the tilting rotors.
p.control.pseudoControlWeights = [1, 3, 30, 30, 3];
p.control.effectorPreferenceWeight = 1e-3;
p.control.effectorChangeWeight = 0.1;
p.control.liftRotorPreferenceStartAirspeed_mps = 12;
p.control.liftRotorPreferenceGain_pmps = 1.0;
p.control.rollLimit_rad = deg2rad(35);
p.control.pitchLimits_rad = deg2rad([-25, 20]);
p.control.maximumAngleOfAttack_rad = deg2rad(14);
p.control.maximumLoadFactor = 2.5;
p.control.liftTrimMinimumDynamicPressure_Pa = 60;
p.control.liftTrimTimeConstant_s = 1.0;
p.control.liftTrimCorrectionLimit_rad = deg2rad(8);
p.control.liftSharingGain = 1.0;
p.control.tiltingThrustShareForAcceleration = 0.5;
p.control.failureResidualThreshold_radps = 80;
p.control.failureDetectionDelay_s = 0.1;
p.control.successFinalPositionError_m = 5;
p.control.abortTransitionOnFailure = true;
p.control.abortDeceleration_mps2 = 1.5;
% Above this dynamic pressure the wing carries the weight, so the outer loop no longer pitches the
% nose down to borrow forward force from the lift rotors: it gives up airspeed instead of height.
p.control.forwardCapacityPitchFadeDynamicPressure_Pa = 150;
p.control.releaseHeadingOnFailure = true;

p.mission.altitude_m = 50;
p.mission.heading_rad = 0;
p.mission.cruiseAirspeed_mps = 26;
p.mission.maximumAcceleration_mps2 = 1.5;
p.mission.initialHover_s = 5;
p.mission.cruiseHold_s = 15;
p.mission.finalHover_s = 8;

p.failure.rotorIndex = 0;
p.failure.onsetTime_s = inf;
p.failure.mode = 'stopped';
p.failure.remainingEffectiveness = 0.5;

p.simulation.plantSubsteps = 1;
p.simulation.logDecimation = 5;
p.simulation.duration_s = [];

p.schedule.airspeed_mps = [0, 30];
p.schedule.tilt_rad = [0, pi/2];
p.schedule.pitch_rad = [0, 0];

p.studies.failureObservationWindow_s = 12;
p.studies.hoverFailureTime_s = 3;
p.studies.cruiseFailureDelay_s = 3;
p.studies.inertiaErrorScale = 1.3;
p.studies.centerOfGravityError_m = 0.05;
p.studies.thrustErrorScale = 0.9;
p.studies.doubletAmplitude_deg = 10;
p.studies.doubletStart_s = 1;
p.studies.doubletHalfPeriod_s = 1.5;
p.studies.doubletDuration_s = 6;
p.studies.innerLoopRates_Hz = [50, 100, 200, 250, 500, 1000];
p.studies.maximumPlantStep_s = 0.002;
p.studies.computationDelays_samples = [0, 1, 2, 4, 6, 8, 12];
p.studies.bandwidthFrequencies_radps = logspace(0, log10(30), 12);
p.studies.layoutTiltingRotorPositions_m = -0.10:0.05:0.30;
p.studies.layoutCantMagnitudes_rad = deg2rad(0:2:16);
p.studies.bandwidthAmplitude_deg = 2;
p.studies.monteCarloBaseSeed = 1000;
p.studies.monteCarloTailAfterTransition_s = 8;
p.studies.monteCarloAltitudeLossLimit_m = 10;
p.studies.monteCarloSpread = struct('massFraction', 0.10, 'inertiaFraction', 0.20, 'centerOfGravityShift_m', 0.03, ...
    'wingCoefficientFraction', 0.20, 'rotorThrustFraction', 0.05, 'maximumTurbulence_mps', 1.5);

p.trim.airspeedGrid_mps = 0:1:32;
p.trim.tiltGrid_rad = deg2rad(0:5:90);
p.trim.pitchGrid_rad = deg2rad(-10:1:16);
p.trim.residualTolerance = 1e-3;
p.trim.regularizationWeight = 1e-7;
p.trim.scheduleSmoothingWindow = 5;
p.trim.bankLimit_rad = deg2rad(5);
end
