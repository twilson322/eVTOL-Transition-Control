function rotorSpeed = rotorSpeedForThrust(thrust, axialAirspeed, parameters)
%ROTORSPEEDFORTHRUST Inverts rotorThrust for nominal rotors (thrust scale of one).
thrust = max(thrust(:)', 0);
inflowTerm = parameters.rotors.axialInflowCoefficient_Nprad * max(axialAirspeed(:)', 0);
rotorSpeed = (inflowTerm + ...
    sqrt(inflowTerm.^2 + 4 * parameters.rotors.thrustCoefficient_Npradps2 * thrust)) ...
    / (2 * parameters.rotors.thrustCoefficient_Npradps2);
end
