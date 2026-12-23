classdef EvtolTests < matlab.unittest.TestCase
    %EVTOLTESTS matlab.unittest entry point for the check functions in this folder.
    %   results = runtests('EvtolTests') runs every tests/test*.m check as its own test, so failures
    %   are reported per check and the suite can feed CI (JUnit, coverage). runAllTests.m runs the
    %   same checks without matlab.unittest.

    properties (TestParameter)
        checkName = discoverChecks()
    end

    methods (TestClassSetup)
        function addRepositoryToPath(testCase)
            testFolder = fileparts(mfilename('fullpath'));
            repositoryRoot = fileparts(testFolder);
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(repositoryRoot));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(repositoryRoot, ...
                'scripts')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(testFolder));
        end
    end

    methods (Test)
        function checkPasses(~, checkName)
            feval(checkName);
        end
    end
end

function checks = discoverChecks()
files = dir(fullfile(fileparts(mfilename('fullpath')), 'test*.m'));
names = erase({files.name}, '.m');
checks = cell2struct(names, names, 2);
end
