function [thrustMinimum, thrustMaximum] = thrustLimits(axialAirspeed, p)
%THRUSTLIMITS Achievable thrust range per rotor at the current axial airflow.
thrustMinimum = evtol.model.rotorThrust(p.rotors.speedMinimum_radps, axialAirspeed, p);
thrustMaximum = evtol.model.rotorThrust(p.rotors.speedMaximum_radps, axialAirspeed, p);
end
