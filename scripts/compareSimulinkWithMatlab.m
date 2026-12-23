function comparison = compareSimulinkWithMatlab(duration_s)
%COMPARESIMULINKWITHMATLAB Runs the Simulink model and evtol.sim.simulateMission on the same
%   deterministic case (noise and turbulence off) and reports the largest state difference.
%   The two share every line of plant, sensor and controller code, so the differences should sit
%   at floating-point round-off. Anything larger means the block wiring or step ordering is wrong.
if nargin < 1
    duration_s = 30;
end
repositoryRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(repositoryRoot);
addpath(fullfile(repositoryRoot, 'scripts'));

p = loadDefaultSetup(repositoryRoot);
p.sensors.enableNoise = false;
p.environment.turbulenceIntensity_mps = 0;
p.simulation.logDecimation = 1;
p.simulation.duration_s = duration_s;
p = evtol.deriveParameters(p);

matlabResult = evtol.sim.simulateMission(p, p, struct('duration_s', duration_s));

modelName = evtol.simulink.buildTransitionModel(p, p, 'evtolTransitionCheck', tempdir);
simulationOutput = sim(modelName, 'StopTime', num2str(duration_s - p.derived.innerLoopStep_s, 17));
simulinkState = timeseriesRows(simulationOutput.stateLog);
index = p.derived.stateIndex;

rowCount = min(size(simulinkState, 1), numel(matlabResult.log.time_s));
positionDifference = simulinkState(1:rowCount, index.position) - matlabResult.log.positionNed_m(1:rowCount, :);
velocityDifference = simulinkState(1:rowCount, index.velocity) - matlabResult.log.velocityNed_mps(1:rowCount, :);

comparison.samplesCompared = rowCount;
comparison.maximumPositionDifference_m = max(abs(positionDifference(:)));
comparison.maximumVelocityDifference_mps = max(abs(velocityDifference(:)));
fprintf('Compared %d samples: max position difference %.3g m, max velocity difference %.3g m/s\n', ...
    rowCount, comparison.maximumPositionDifference_m, comparison.maximumVelocityDifference_mps);
close_system(modelName, 0);
end

function rows = timeseriesRows(series)
data = squeeze(series.Data);
if size(data, 1) ~= numel(series.Time)
    data = data.';
end
rows = data;
end
