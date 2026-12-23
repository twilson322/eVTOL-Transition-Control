function thrust = rotorThrust(rotorSpeed, axialAirspeed, parameters)
%ROTORTHRUST Thrust of each rotor, reduced linearly by airflow along its axis.
rotorSpeed = rotorSpeed(:)';
axialAirspeed = max(axialAirspeed(:)', 0);
thrust = parameters.rotors.thrustCoefficient_Npradps2 * rotorSpeed.^2 ...
    - parameters.rotors.axialInflowCoefficient_Nprad * rotorSpeed .* axialAirspeed;
thrust = max(thrust, 0) .* parameters.rotors.thrustScale;
end
