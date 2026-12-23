function rotorSpeed = rotorSpeedForThrust(thrust, axialAirspeed, p)
%ROTORSPEEDFORTHRUST Inverts rotorThrust for nominal rotors (thrust scale of one).
thrust = max(thrust(:)', 0);
inflowTerm = p.rotors.axialInflowCoefficient_Nprad * max(axialAirspeed(:)', 0);
rotorSpeed = (inflowTerm + sqrt(inflowTerm.^2 + 4 * p.rotors.thrustCoefficient_Npradps2 * thrust)) ...
    / (2 * p.rotors.thrustCoefficient_Npradps2);
end
