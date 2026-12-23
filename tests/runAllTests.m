function results = runAllTests()
%RUNALLTESTS Runs every tests/test*.m function and prints a summary.
testFolder = fileparts(mfilename('fullpath'));
addpath(fileparts(testFolder));
addpath(testFolder);
files = dir(fullfile(testFolder, 'test*.m'));
results = struct('name', {}, 'passed', {}, 'seconds', {}, 'message', {});
for fileIndex = 1:numel(files)
    [~, name] = fileparts(files(fileIndex).name);
    started = tic;
    try
        feval(name);
        passed = true;
        message = '';
    catch caught
        passed = false;
        message = caught.message;
    end
    results(end + 1) = struct('name', name, 'passed', passed, 'seconds', toc(started), ... %#ok<AGROW>
        'message', message);
    fprintf('%-48s %s  (%.1f s) %s\n', name, ternary(passed, 'PASS', 'FAIL'), ...
        results(end).seconds, message);
end
fprintf('%d of %d tests passed\n', sum([results.passed]), numel(results));
end

function value = ternary(condition, whenTrue, whenFalse)
if condition
    value = whenTrue;
else
    value = whenFalse;
end
end
