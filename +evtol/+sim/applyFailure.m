function p = applyFailure(p)
%APPLYFAILURE Switches the plant into the configured rotor failure mode.
rotorIndex = p.failure.rotorIndex;
switch p.failure.mode
    case 'stopped'
        p.activeFailure.rotorStopped(rotorIndex) = true;
    case 'stuck'
        p.activeFailure.rotorStuck(rotorIndex) = true;
    case 'partial'
        p.rotors.thrustScale(rotorIndex) = p.rotors.thrustScale(rotorIndex) * p.failure.remainingEffectiveness;
end
end
