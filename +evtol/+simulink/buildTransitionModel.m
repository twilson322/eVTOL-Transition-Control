function modelName = buildTransitionModel(plant, controllerModel, modelName, outputFolder)
%BUILDTRANSITIONMODEL Builds and saves a Simulink model that closes the loop around the same plant,
%   sensor and controller code as evtol.sim.simulateMission, using MATLAB System blocks.
%
%   modelName = evtol.simulink.buildTransitionModel(plant, controllerModel)
%   plant and controllerModel are parameter structs with the trim schedule attached (see
%   scripts/loadDefaultSetup). Passing different structs reproduces model-error studies.
%   Both are stored in the model workspace as evtolPlantParameters and evtolControllerParameters.
%   The fixed step is 1/controllerModel.control.innerLoopRate_Hz; the controller runs its outer
%   loop internally at controllerModel.control.outerLoopRate_Hz. Requires R2020a or newer.
if nargin < 3 || isempty(modelName)
    modelName = 'evtolTransition';
end
if nargin < 4 || isempty(outputFolder)
    outputFolder = pwd;
end
if plant.derived.innerLoopStep_s ~= controllerModel.derived.innerLoopStep_s
    error('evtol:mismatchedLoopRate', ...
        'plant and controllerModel must share control.innerLoopRate_Hz.');
end
stepSize = controllerModel.derived.innerLoopStep_s;
stepText = num2str(stepSize, 17);

if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
new_system(modelName);
set_param(modelName, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', ...
    stepText, ...
    'StopTime', num2str(controllerModel.derived.duration_s, 17), 'ReturnWorkspaceOutputs', 'on');
modelWorkspace = get_param(modelName, 'ModelWorkspace');
assignin(modelWorkspace, 'evtolPlantParameters', plant);
assignin(modelWorkspace, 'evtolControllerParameters', controllerModel);

plantBlock = addSystemBlock(modelName, 'Vehicle Plant', 'evtol.simulink.VehiclePlant', ...
    [700, 100, 880, 260], 'evtolPlantParameters');
sensorBlock = addSystemBlock(modelName, 'Sensors', 'evtol.simulink.SensorSuite', ...
    [80, 380, 260, 640], 'evtolPlantParameters');
controllerBlock = addSystemBlock(modelName, 'INDI Transition Controller', ...
    'evtol.simulink.TransitionController', [400, 360, 600, 680], 'evtolControllerParameters');
clockBlock = [modelName, '/Clock'];
add_block('simulink/Sources/Digital Clock', clockBlock, 'SampleTime', stepText, 'Position', ...
    [300, 700, 340, 730]);

plantName = get_param(plantBlock, 'Name');
sensorName = get_param(sensorBlock, 'Name');
controllerName = get_param(controllerBlock, 'Name');
for port = 1:3
    connectPorts(modelName, plantName, port, sensorName, port);
end
for port = 1:9
    connectPorts(modelName, sensorName, port, controllerName, port);
end
connectPorts(modelName, 'Clock', 1, controllerName, 10);
for port = 1:3
    connectPorts(modelName, controllerName, port, plantName, port);
end

logNames = {'stateLog', 'specificForceLog', 'windLog'};
for port = 1:3
    addLogger(modelName, plantName, port, logNames{port}, [960, 80 + 70 * (port - 1)]);
end
commandLogNames = {'rotorSpeedCommandLog', 'surfaceCommandLog', 'tiltCommandLog', ...
    'detectedFailureLog'};
for port = 1:4
    addLogger(modelName, controllerName, port, commandLogNames{port}, [700, 360 + 70 * (port - 1)]);
end

save_system(modelName, fullfile(outputFolder, [modelName, '.slx']));
end

function block = addSystemBlock(modelName, blockName, className, position, parameterVariable)
block = [modelName, '/', blockName];
add_block('simulink/User-Defined Functions/MATLAB System', block, 'System', className, ...
    'Position', position);
set_param(block, 'Parameters', parameterVariable);
end

function connectPorts(modelName, sourceName, sourcePort, targetName, targetPort)
add_line(modelName, sprintf('%s/%d', sourceName, sourcePort), ...
    sprintf('%s/%d', targetName, targetPort), 'autorouting', 'on');
end

function addLogger(modelName, sourceName, sourcePort, variableName, topLeft)
loggerName = ['Log ', variableName];
add_block('simulink/Sinks/To Workspace', [modelName, '/', loggerName], 'VariableName', ...
    variableName, ...
    'SaveFormat', 'Timeseries', 'Position', [topLeft, topLeft + [120, 30]]);
connectPorts(modelName, sourceName, sourcePort, loggerName, 1);
end
