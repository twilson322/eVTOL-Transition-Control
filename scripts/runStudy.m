function runStudy(studyName, caseRange)
%RUNSTUDY Runs one named study and saves its results under results/. Monte Carlo cases are saved
%   one file per case, so an interrupted campaign resumes where it stopped.
repositoryRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(repositoryRoot);
addpath(fullfile(repositoryRoot, 'scripts'));
resultsFolder = fullfile(repositoryRoot, 'results');
nominal = loadDefaultSetup(repositoryRoot);

switch studyName
    case 'nominal'
        result = evtol.sim.simulateMission(nominal, nominal);
        save('-v7', fullfile(resultsFolder, 'study_nominal.mat'), 'result');

    case 'layout'
        study = evtol.analysis.faultTolerantLayoutStudy(nominal, nominal.studies.layoutTiltingRotorPositions_m, nominal.studies.layoutCantMagnitudes_rad);
        study.nominalYawAuthority_radps2 = evtol.analysis.hoverYawAuthority(nominal);
        save('-v7', fullfile(resultsFolder, 'study_layout.mat'), 'study');

    case 'failureMap'
        rotors = [1, 3, 5];
        airspeeds = [0, 5, 10, 15, 20, 26];
        rows = [];
        for rotor = rotors
            for airspeed = airspeeds
                p = nominal;
                p.failure.rotorIndex = rotor;
                p.failure.onsetTime_s = failureOnsetForAirspeed(airspeed, nominal);
                p = evtol.deriveParameters(p);
                result = evtol.sim.simulateMission(p, p, struct('duration_s', p.failure.onsetTime_s + p.studies.failureObservationWindow_s));
                rows = [rows; rotor, airspeed, result.crashed, result.metrics.altitudeLossAfterFailure_m, ...
                    rad2deg(result.metrics.maximumAttitudeExcursionAfterFailure_rad), result.detectionTime_s(rotor) - p.failure.onsetTime_s]; %#ok<AGROW>
                fprintf('failure rotor %d at %4.1f m/s: crashed %d, altitude loss %.2f m, attitude excursion %.1f deg\n', rows(end, 1:5));
                if rotor == 5 && airspeed == 10
                    exampleFailure = result; %#ok<NASGU>
                end
            end
        end
        columns = {'rotor', 'airspeed_mps', 'crashed', 'altitudeLoss_m', 'attitudeExcursion_deg', 'detectionLatency_s'};
        save('-v7', fullfile(resultsFolder, 'study_failureMap.mat'), 'rows', 'columns', 'exampleFailure');

    case 'robustness'
        variants = {'nominal', 'modelError'};
        controllers = {'indi', 'ndi'};
        summary = [];
        for variantIndex = 1:2
            for controllerIndex = 1:2
                model = nominal;
                model.control.type = controllers{controllerIndex};
                model = evtol.deriveParameters(model);
                plant = model;
                if strcmp(variants{variantIndex}, 'modelError')
                    plant.vehicle.inertia_kgm2 = nominal.vehicle.inertia_kgm2 * nominal.studies.inertiaErrorScale;
                    plant.vehicle.centerOfGravityOffsetBody_m = [nominal.studies.centerOfGravityError_m; 0; 0];
                    plant.rotors.thrustScale = nominal.studies.thrustErrorScale * ones(1, nominal.derived.rotorCount);
                    plant = evtol.deriveParameters(plant);
                end
                result = runDoublet(plant, model);
                runs(variantIndex, controllerIndex) = result; %#ok<AGROW,NASGU>
                summary = [summary; variantIndex, controllerIndex, modelFollowingError(result, model), steadyPitchError(result, nominal), result.crashed, doubletTrackingError(result, nominal)]; %#ok<AGROW>
                fprintf('%s plant, %s: roll model-following RMS %.2f deg, steady pitch error %.2f deg, crashed %d\n', ...
                    variants{variantIndex}, controllers{controllerIndex}, summary(end, 3:5));
            end
        end
        summaryColumns = {'variant', 'controller', 'modelFollowingRms_deg', 'steadyPitchError_deg', 'crashed', 'trackingRms_deg'};
        save('-v7', fullfile(resultsFolder, 'study_robustness.mat'), 'summary', 'summaryColumns', 'runs', 'variants', 'controllers');

    case 'rateSweep'
        rates = nominal.studies.innerLoopRates_Hz;
        rows = [];
        for rate = rates
            p = nominal;
            p.control.innerLoopRate_Hz = rate;
            p.control.outerLoopRate_Hz = rate / round(rate / 100);
            p.simulation.plantSubsteps = max(1, ceil((1 / rate) / nominal.studies.maximumPlantStep_s));
            p = evtol.deriveParameters(p);
            result = runDoublet(p, p);
            rows = [rows; rate, modelFollowingError(result, p), doubletTrackingError(result, nominal), result.crashed]; %#ok<AGROW>
            fprintf('inner loop %4d Hz: roll model-following RMS %.3f deg, tracking RMS %.2f deg, crashed %d\n', rows(end, :));
        end
        delays = nominal.studies.computationDelays_samples;
        delayRows = [];
        for delay = delays
            p = nominal;
            p.control.computationDelay_samples = delay;
            p = evtol.deriveParameters(p);
            result = runDoublet(p, p);
            delayRows = [delayRows; delay, 1000 * delay * p.derived.innerLoopStep_s, modelFollowingError(result, p), doubletTrackingError(result, nominal), result.crashed]; %#ok<AGROW>
            fprintf('delay %2d samples (%4.0f ms): roll model-following RMS %.3f deg, tracking RMS %.2f deg, crashed %d\n', delayRows(end, :));
        end
        rateColumns = {'innerLoopRate_Hz', 'modelFollowingRms_deg', 'trackingRms_deg', 'crashed'};
        delayColumns = {'delay_samples', 'delay_ms', 'modelFollowingRms_deg', 'trackingRms_deg', 'crashed'};
        save('-v7', fullfile(resultsFolder, 'study_rateSweep.mat'), 'rows', 'delayRows', 'rateColumns', 'delayColumns');

    case 'bandwidth'
        frequencies = nominal.studies.bandwidthFrequencies_radps;
        gains = zeros(size(frequencies));
        phases = zeros(size(frequencies));
        p = nominal;
        p.sensors.enableNoise = false;
        p.simulation.logDecimation = 1;
        p = evtol.deriveParameters(p);
        amplitude = deg2rad(nominal.studies.bandwidthAmplitude_deg);
        for k = 1:numel(frequencies)
            frequency = frequencies(k);
            duration = max(4, 6 * 2 * pi / frequency);
            reference = @(time, model) evtol.analysis.attitudeSineReference(time, model, 1, amplitude, frequency);
            result = evtol.sim.simulateMission(p, p, struct('duration_s', duration, 'referenceFunction', reference));
            [gains(k), phases(k)] = evtol.analysis.sineDwellResponse(result.log.time_s, result.log.eulerReference_rad(:, 1), result.log.euler_rad(:, 1), frequency, 2);
            fprintf('%6.2f rad/s: gain %.3f, phase %.1f deg\n', frequency, gains(k), phases(k));
        end
        [bandwidth, phaseDelay, details] = evtol.analysis.bandwidthAndPhaseDelay(frequencies, gains, phases);
        fprintf('roll bandwidth %.2f rad/s, phase delay %.3f s\n', bandwidth, phaseDelay);
        save('-v7', fullfile(resultsFolder, 'study_bandwidth.mat'), 'frequencies', 'gains', 'phases', 'bandwidth', 'phaseDelay', 'details');

    case 'showcase'
        hover = nominal;
        hover.failure.rotorIndex = 1;
        hover.failure.onsetTime_s = nominal.studies.hoverFailureTime_s;
        hover = evtol.deriveParameters(hover);
        hoverFailure = evtol.sim.simulateMission(hover, hover, struct('duration_s', hover.failure.onsetTime_s + nominal.studies.failureObservationWindow_s));
        geometry.rotorPosition_m = nominal.rotors.positionBody_m;
        geometry.isTilting = nominal.rotors.isTilting;
        geometry.spinDirection = nominal.rotors.spinDirection;
        geometry.cantAngle_rad = nominal.rotors.cantAngle_rad;
        geometry.diskRadius_m = nominal.rotors.diskRadius_m;
        geometry.wingSpan_m = nominal.wing.span_m;
        geometry.wingChord_m = nominal.wing.meanChord_m;
        geometry.maximumThrust_N = nominal.rotors.thrustCoefficient_Npradps2 * max(nominal.rotors.speedMaximum_radps)^2;
        schedule = nominal.schedule;
        fprintf('hover failure of rotor 1: altitude loss %.2f m, final position error %.2f m\n', ...
            hoverFailure.metrics.altitudeLossAfterFailure_m, hoverFailure.metrics.finalPositionError_m);
        save('-v7', fullfile(resultsFolder, 'study_showcase.mat'), 'hoverFailure', 'geometry', 'schedule');

    case 'monteCarlo'
        spread = nominal.studies.monteCarloSpread;
        caseFolder = fullfile(resultsFolder, 'monteCarlo');
        if ~exist(caseFolder, 'dir'); mkdir(caseFolder); end
        duration = nominal.derived.missionTimes.accelerationEnd_s + nominal.studies.monteCarloTailAfterTransition_s;
        for caseIndex = caseRange
            caseFile = fullfile(caseFolder, sprintf('case_%04d.mat', caseIndex));
            if exist(caseFile, 'file'); continue; end
            [plant, model, caseInfo] = evtol.analysis.sampleMonteCarloCase(nominal, nominal.studies.monteCarloBaseSeed + caseIndex, spread);
            result = evtol.sim.simulateMission(plant, model, struct('duration_s', duration));
            outcome.caseInfo = caseInfo;
            outcome.crashed = result.crashed;
            outcome.altitudeLoss_m = result.metrics.altitudeLossAfterFailure_m;
            outcome.attitudeExcursion_deg = rad2deg(result.metrics.maximumAttitudeExcursionAfterFailure_rad);
            outcome.maximumAngleOfAttack_deg = rad2deg(result.metrics.maximumAngleOfAttack_rad);
            outcome.detectionLatency_s = result.detectionTime_s(caseInfo.failedRotor) - caseInfo.failureOnset_s;
            outcome.airspeedAtFailure_mps = interp1(result.log.time_s, result.log.airspeed_mps, min(caseInfo.failureOnset_s, result.log.time_s(end)));
            outcome.success = ~outcome.crashed && outcome.altitudeLoss_m < nominal.studies.monteCarloAltitudeLossLimit_m;
            save('-v7', caseFile, 'outcome');
            fprintf('case %3d: rotor %d at %5.1f m/s, success %d, altitude loss %.2f m\n', caseIndex, caseInfo.failedRotor, outcome.airspeedAtFailure_mps, outcome.success, outcome.altitudeLoss_m);
        end

    otherwise
        error('evtol:unknownStudy', 'Unknown study ''%s''.', studyName);
end
end

function onset = failureOnsetForAirspeed(airspeed, p)
if airspeed <= 0
    onset = p.studies.hoverFailureTime_s;
elseif airspeed >= p.mission.cruiseAirspeed_mps
    onset = p.derived.missionTimes.accelerationEnd_s + p.studies.cruiseFailureDelay_s;
else
    onset = evtol.analysis.missionTimeAtAirspeed(airspeed, 'acceleration', p);
end
end

function result = runDoublet(plant, model)
s = model.studies;
reference = @(time, p) evtol.analysis.attitudeDoubletReference(time, p, 1, deg2rad(s.doubletAmplitude_deg), s.doubletStart_s, s.doubletHalfPeriod_s);
result = evtol.sim.simulateMission(plant, model, struct('duration_s', s.doubletDuration_s, 'referenceFunction', reference));
end

function errorDeg = doubletTrackingError(result, p)
window = result.log.time_s >= p.studies.doubletStart_s;
rollError = result.log.euler_rad(window, 1) - result.log.eulerReference_rad(window, 1);
errorDeg = rad2deg(sqrt(mean(rollError.^2)));
if result.crashed; errorDeg = inf; end
end

function errorDeg = modelFollowingError(result, p)
if result.crashed
    errorDeg = inf;
else
    errorDeg = evtol.analysis.rollModelFollowingError(result.log, p, p.studies.doubletStart_s);
end
end

function errorDeg = steadyPitchError(result, p)
window = result.log.time_s > 0.5 & result.log.time_s < p.studies.doubletStart_s;
errorDeg = rad2deg(mean(abs(result.log.euler_rad(window, 2) - result.log.eulerReference_rad(window, 2))));
end
