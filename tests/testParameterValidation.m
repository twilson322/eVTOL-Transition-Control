function testParameterValidation()
%Invalid parameter sets fail with specific error identifiers.
expectError(@() evtol.deriveParameters(setField(evtol.defaultParameters(), 'vehicle', 'mass_kg', ...
    -1)), 'evtol:nonPositiveParameter');
expectError(@() evtol.deriveParameters(setField(evtol.defaultParameters(), 'vehicle', ...
    'inertia_kgm2', [1 2 0;
    0 1 0;
    0 0 1])), 'evtol:invalidInertia');
expectError(@() evtol.deriveParameters(setField(evtol.defaultParameters(), 'control', ...
    'outerLoopRate_Hz', 600)), 'evtol:invalidLoopRates');
expectError(@() evtol.deriveParameters(setField(evtol.defaultParameters(), 'control', ...
    'outerLoopRate_Hz', 300)), 'evtol:invalidLoopRates');
expectError(@() evtol.deriveParameters(setField(evtol.defaultParameters(), 'rotors', ...
    'spinDirection', [1 1 1 1 1 0])), 'evtol:invalidSpinDirection');
expectError(@() evtol.deriveParameters(setField(evtol.defaultParameters(), 'failure', 'mode', ...
    'exploded')), 'evtol:invalidFailureMode');
expectError(@() evtol.deriveParameters(setField(evtol.defaultParameters(), 'control', ...
    'computationDelay_samples', 1.5)), 'evtol:invalidDelay');
end

function parameters = setField(parameters, group, name, value)
parameters.(group).(name) = value;
end

function expectError(action, identifier)
try
    action();
catch caught
    assert(strcmp(caught.identifier, identifier), 'expected %s, got %s', identifier, ...
        caught.identifier);
    return
end
error('tests:noError', 'expected error %s was not thrown', identifier);
end
