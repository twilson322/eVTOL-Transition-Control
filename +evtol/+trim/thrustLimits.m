function [thrustMinimum, thrustMaximum] = thrustLimits(axialAirspeed, parameters)
%THRUSTLIMITS Achievable thrust range per rotor at the current axial airflow.
thrustMinimum = evtol.model.rotorThrust(parameters.rotors.speedMinimum_radps, axialAirspeed, ...
    parameters);
thrustMaximum = evtol.model.rotorThrust(parameters.rotors.speedMaximum_radps, axialAirspeed, ...
    parameters);
end
