function thrust = rotorThrust(rotorSpeed, axialAirspeed, p)
%ROTORTHRUST Thrust of each rotor, reduced linearly by airflow along its axis.
rotorSpeed = rotorSpeed(:)';
axialAirspeed = max(axialAirspeed(:)', 0);
thrust = p.rotors.thrustCoefficient_Npradps2 * rotorSpeed.^2 ...
    - p.rotors.axialInflowCoefficient_Nprad * rotorSpeed .* axialAirspeed;
thrust = max(thrust, 0) .* p.rotors.thrustScale;
end
