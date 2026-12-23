function parameters = applyFailure(parameters)
%APPLYFAILURE Switches the plant into the configured rotor failure mode.
rotorIndex = parameters.failure.rotorIndex;
switch parameters.failure.mode
    case 'stopped'
        parameters.activeFailure.rotorStopped(rotorIndex) = true;
    case 'stuck'
        parameters.activeFailure.rotorStuck(rotorIndex) = true;
    case 'partial'
        parameters.rotors.thrustScale(rotorIndex) = parameters.rotors.thrustScale(rotorIndex) * ...
            parameters.failure.remainingEffectiveness;
end
end
