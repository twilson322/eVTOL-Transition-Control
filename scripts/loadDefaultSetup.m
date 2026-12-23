function parameters = loadDefaultSetup(repositoryRoot)
%LOADDEFAULTSETUP Default parameters with the trim schedule attached. The corridor is cached, and
%   the cache is reused only when every parameter group it was computed from is unchanged.
corridorFile = fullfile(repositoryRoot, 'results', 'corridor_default.mat');
parameters = evtol.deriveParameters(evtol.defaultParameters());
corridorInputs = struct('vehicle', parameters.vehicle, 'wing', parameters.wing, 'rotors', ...
    parameters.rotors, ...
    'surfaces', parameters.surfaces, 'environment', parameters.environment, 'trim', ...
        parameters.trim);

cacheIsCurrent = false;
if exist(corridorFile, 'file')
    loaded = load(corridorFile);
    cacheIsCurrent = isfield(loaded, 'corridorInputs') && ...
        isequal(loaded.corridorInputs, corridorInputs);
end
if cacheIsCurrent
    corridor = loaded.corridor;
else
    corridor = evtol.trim.computeTransitionCorridor(parameters);
    save('-v7', corridorFile, 'corridor', 'corridorInputs');
end
parameters = evtol.trim.attachSchedule(parameters, corridor);
end
