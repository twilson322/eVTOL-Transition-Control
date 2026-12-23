function p = loadDefaultSetup(repositoryRoot)
%LOADDEFAULTSETUP Default parameters with the trim schedule attached. The corridor is cached, and the
%   cache is reused only when every parameter group it was computed from is unchanged.
corridorFile = fullfile(repositoryRoot, 'results', 'corridor_default.mat');
p = evtol.deriveParameters(evtol.defaultParameters());
corridorInputs = struct('vehicle', p.vehicle, 'wing', p.wing, 'rotors', p.rotors, ...
    'surfaces', p.surfaces, 'environment', p.environment, 'trim', p.trim);

cacheIsCurrent = false;
if exist(corridorFile, 'file')
    loaded = load(corridorFile);
    cacheIsCurrent = isfield(loaded, 'corridorInputs') && isequal(loaded.corridorInputs, corridorInputs);
end
if cacheIsCurrent
    corridor = loaded.corridor;
else
    corridor = evtol.trim.computeTransitionCorridor(p);
    save('-v7', corridorFile, 'corridor', 'corridorInputs');
end
p = evtol.trim.attachSchedule(p, corridor);
end
