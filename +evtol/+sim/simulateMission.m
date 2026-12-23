function result = simulateMission(plant, controllerModel, options)
%SIMULATEMISSION Closed-loop flight of the mission reference.
%   plant is the true vehicle; controllerModel is what the controller believes. Passing different
%   parameter sets is how model-error and Monte Carlo studies are run.
%   options.duration_s overrides the mission length; options.referenceFunction replaces the mission.
if nargin < 3
    options = struct();
end
if isfield(options, 'duration_s'); duration = options.duration_s; else; ...
    duration = controllerModel.derived.duration_s; end
if isfield(options, 'referenceFunction'); referenceFunction = options.referenceFunction; else; ...
    referenceFunction = @evtol.guidance.missionReference; end

rng(plant.sensors.randomSeed);
stepSize = controllerModel.derived.innerLoopStep_s;
substeps = plant.simulation.plantSubsteps;
stepCount = round(duration / stepSize);
index = plant.derived.stateIndex;
rotorCount = plant.derived.rotorCount;

plant.activeFailure.rotorStopped = false(1, rotorCount);
plant.activeFailure.rotorStuck = false(1, rotorCount);
failureApplied = false;

state = evtol.sim.initialHoverState(plant);
appliedCommand.rotorSpeed_radps = state(index.rotorSpeed)';
appliedCommand.surface_rad = state(index.surface)';
appliedCommand.tilt_rad = state(index.tilt);
gustNed = zeros(3, 1);
windNed = plant.environment.meanWindNed_mps;

[~, specificForce] = evtol.model.stateDerivative(state, appliedCommand, windNed, plant);
measurement = evtol.model.sampleSensors(state, specificForce, windNed, [], 0, plant);
initialThrust = evtol.model.rotorThrust(measurement.rotorSpeed_radps, zeros(1, rotorCount), ...
    controllerModel);
controller = evtol.control.initializeController(measurement, ...
    [initialThrust, measurement.surface_rad], controllerModel);

decimation = plant.simulation.logDecimation;
logCount = floor((stepCount - 1) / decimation) + 1;
log = preallocateLog(logCount, rotorCount);
logRow = 0;
crashed = false;

for step = 0:stepCount - 1
    time = step * stepSize;
    if ~failureApplied && plant.failure.rotorIndex > 0 && time >= plant.failure.onsetTime_s
        plant = evtol.sim.applyFailure(plant);
        failureApplied = true;
    end

    velocityAir = state(index.velocity) - windNed;
    gustNed = evtol.model.updateTurbulence(gustNed, norm(velocityAir), stepSize, plant);
    windNed = plant.environment.meanWindNed_mps + gustNed;

    [~, specificForce, extra] = evtol.model.stateDerivative(state, appliedCommand, windNed, plant);
    measurement = evtol.model.sampleSensors(state, specificForce, windNed, measurement, step, ...
        plant);
    reference = referenceFunction(time, controllerModel);
    [controller, appliedCommand, telemetry] = evtol.control.controllerStep(controller, ...
        measurement, reference, controllerModel, time);

    if mod(step, decimation) == 0
        logRow = logRow + 1;
        log = recordLogRow(log, logRow, time, state, extra, controller.activeReference, ...
            controller, appliedCommand, telemetry, index);
    end

    for substep = 1:substeps
        state = evtol.model.rungeKutta4Step(state, appliedCommand, windNed, plant, ...
            stepSize / substeps);
    end

    [roll, pitch] = evtol.math.quaternionToEuler(state(index.quaternion));
    if state(index.position(3)) > 0 || abs(roll) > pi/2 || abs(pitch) > pi/2 || ...
        any(~isfinite(state))
        crashed = true;
        break
    end
end

log = trimLog(log, logRow);
result.log = log;
result.crashed = crashed;
result.detectionTime_s = controller.detectionTime_s;
result.failureOnset_s = plant.failure.onsetTime_s;
result.metrics = evtol.sim.computeMetrics(log, crashed, plant, controllerModel);
end

function log = preallocateLog(rowCount, rotorCount)
log.time_s = zeros(rowCount, 1);
log.positionNed_m = zeros(rowCount, 3);
log.velocityNed_mps = zeros(rowCount, 3);
log.euler_rad = zeros(rowCount, 3);
log.eulerReference_rad = zeros(rowCount, 3);
log.bodyRate_radps = zeros(rowCount, 3);
log.rateCommand_radps = zeros(rowCount, 3);
log.airspeed_mps = zeros(rowCount, 1);
log.angleOfAttack_rad = zeros(rowCount, 1);
log.rotorSpeed_radps = zeros(rowCount, rotorCount);
log.thrust_N = zeros(rowCount, rotorCount);
log.surface_rad = zeros(rowCount, 3);
log.tilt_rad = zeros(rowCount, 1);
log.tiltCommand_rad = zeros(rowCount, 1);
log.positionReferenceNed_m = zeros(rowCount, 3);
log.velocityReferenceNed_mps = zeros(rowCount, 3);
log.specificForceCommandBody_mps2 = zeros(rowCount, 2);
log.pseudoControlDemand = zeros(rowCount, 5);
log.achievedPseudoControl = zeros(rowCount, 5);
log.effectorSaturated = false(rowCount, rotorCount + 3);
log.detectedFailure = false(rowCount, rotorCount);
log.pitchTrimCorrection_rad = zeros(rowCount, 1);
log.abortActive = false(rowCount, 1);
log.allocationConverged = true(rowCount, 1);
end

function log = recordLogRow(log, row, time, state, extra, reference, controller, appliedCommand, ...
    telemetry, index)
log.time_s(row) = time;
log.positionNed_m(row, :) = state(index.position)';
log.velocityNed_mps(row, :) = state(index.velocity)';
[roll, pitch, yaw] = evtol.math.quaternionToEuler(state(index.quaternion));
log.euler_rad(row, :) = [roll, pitch, yaw];
[rollReference, pitchReference, yawReference] = ...
    evtol.math.quaternionToEuler(controller.quaternionReference);
log.eulerReference_rad(row, :) = [rollReference, pitchReference, yawReference];
log.bodyRate_radps(row, :) = state(index.bodyRate)';
log.rateCommand_radps(row, :) = telemetry.rateCommand_radps';
log.airspeed_mps(row) = extra.airData.airspeed_mps;
log.angleOfAttack_rad(row) = extra.airData.angleOfAttack_rad;
log.rotorSpeed_radps(row, :) = state(index.rotorSpeed)';
log.thrust_N(row, :) = extra.thrust_N;
log.allocationConverged(row) = telemetry.allocationConverged;
log.surface_rad(row, :) = state(index.surface)';
log.tilt_rad(row) = state(index.tilt);
log.tiltCommand_rad(row) = appliedCommand.tilt_rad;
log.positionReferenceNed_m(row, :) = reference.positionNed_m';
log.velocityReferenceNed_mps(row, :) = reference.velocityNed_mps';
log.specificForceCommandBody_mps2(row, :) = controller.specificForceCommandBody';
log.pseudoControlDemand(row, :) = telemetry.pseudoControlDemand';
log.achievedPseudoControl(row, :) = telemetry.achievedPseudoControl';
log.effectorSaturated(row, :) = telemetry.saturated';
log.detectedFailure(row, :) = controller.detectedFailure;
log.pitchTrimCorrection_rad(row) = controller.pitchTrimCorrection;
log.abortActive(row) = controller.abortActive;
end

function log = trimLog(log, rowCount)
fields = fieldnames(log);
for fieldIndex = 1:numel(fields)
    log.(fields{fieldIndex}) = log.(fields{fieldIndex})(1:rowCount, :);
end
end
