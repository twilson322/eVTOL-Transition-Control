function p = setupWithSchedule()
%Default parameters plus the cached trim schedule shared by the closed-loop tests.
repositoryRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repositoryRoot, 'scripts'));
p = loadDefaultSetup(repositoryRoot);
end
