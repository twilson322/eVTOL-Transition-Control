function [plant, controllerModel, caseInfo] = sampleMonteCarloCase(nominal, caseSeed, spread)
%SAMPLEMONTECARLOCASE Draws one perturbed plant (the controller keeps the nominal model), a
%   turbulence level and a rotor failure at a random time in the transition window.
rng(caseSeed);
plant = nominal;
uniform = @(halfWidth) (2 * rand - 1) * halfWidth;
caseInfo.massScale = 1 + uniform(spread.massFraction);
caseInfo.inertiaScale = 1 + uniform(spread.inertiaFraction);
caseInfo.centerOfGravityShift_m = uniform(spread.centerOfGravityShift_m);
caseInfo.wingCoefficientScale = 1 + uniform(spread.wingCoefficientFraction);
caseInfo.rotorThrustScale = 1 + uniform(spread.rotorThrustFraction) * ...
    ones(1, nominal.derived.rotorCount) ...
    + 0.25 * spread.rotorThrustFraction * (2 * rand(1, nominal.derived.rotorCount) - 1);
caseInfo.turbulenceIntensity_mps = rand * spread.maximumTurbulence_mps;
caseInfo.failedRotor = randi(nominal.derived.rotorCount);
times = nominal.derived.missionTimes;
caseInfo.failureOnset_s = times.accelerationStart_s + ...
    rand * (times.accelerationEnd_s - times.accelerationStart_s);

plant.vehicle.mass_kg = nominal.vehicle.mass_kg * caseInfo.massScale;
plant.vehicle.inertia_kgm2 = nominal.vehicle.inertia_kgm2 * caseInfo.inertiaScale;
plant.vehicle.centerOfGravityOffsetBody_m = [caseInfo.centerOfGravityShift_m; 0; 0];
plant.wing.coefficientScale = caseInfo.wingCoefficientScale;
plant.rotors.thrustScale = caseInfo.rotorThrustScale;
plant.environment.turbulenceIntensity_mps = caseInfo.turbulenceIntensity_mps;
plant.failure.rotorIndex = caseInfo.failedRotor;
plant.failure.onsetTime_s = caseInfo.failureOnset_s;
plant.failure.mode = 'stopped';
plant.sensors.randomSeed = caseSeed;
plant = evtol.deriveParameters(plant);
controllerModel = nominal;
end
