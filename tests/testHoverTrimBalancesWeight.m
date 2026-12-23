function testHoverTrimBalancesWeight()
%Hover trim rotor forces cancel weight and every moment, rotor speeds match the thrust law, the
%induced power matches momentum theory, and an underpowered vehicle is reported as unable to hover.
parameters = evtol.deriveParameters(evtol.defaultParameters());
trim = evtol.trim.solveTrim(0, 0, 0, parameters);
assert(trim.isFeasible, 'default vehicle cannot hover');

weight = parameters.vehicle.mass_kg * parameters.environment.gravity_mps2;
[forceBody, momentBody] = evtol.model.rotorLoads(trim.rotorSpeed_radps(:)', 0, zeros(3, 1), ...
    zeros(3, 1), parameters);
assert(norm(forceBody - [0;
    0;
    -weight]) / weight < 1e-3, 'hover rotor force does not cancel weight');
assert(norm(momentBody) < 1e-2, 'hover rotor moments do not cancel (%.3g N m)', norm(momentBody));
assert(max(abs(parameters.rotors.thrustCoefficient_Npradps2 * trim.rotorSpeed_radps.^2 - ...
    trim.thrust_N)) < 1e-6);

idealPower = sum(trim.thrust_N.^1.5) / ...
    sqrt(2 * parameters.environment.airDensity_kgpm3 * parameters.derived.diskArea_m2);
assert(abs(trim.inducedPower_W - idealPower) / idealPower < 1e-9, ...
    'hover power differs from momentum theory');

parameters.rotors.speedMaximum_radps(:) = 300;
parameters = evtol.deriveParameters(parameters);
underpoweredTrim = evtol.trim.solveTrim(0, 0, 0, parameters);
assert(~underpoweredTrim.isFeasible, 'an underpowered vehicle was reported as able to hover');
end
