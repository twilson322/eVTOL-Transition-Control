function effectiveness = controlEffectiveness(velocityAirBody, tilt, rotorSpeed, disabledRotors, ...
    parameters)
%CONTROLEFFECTIVENESS Change in [body x and z specific force; body angular acceleration]
%   per newton of rotor thrust and per radian of [aileron, elevator, rudder] deflection.
%   A thrust change needs a rotor speed change, which also changes the rotor's in-plane drag.
axesBody = evtol.model.rotorAxes(tilt, parameters);
axialAirspeed = velocityAirBody' * axesBody;
inPlaneVelocity = velocityAirBody - axesBody .* axialAirspeed;
thrustPerRotorSpeed = 2 * parameters.rotors.thrustCoefficient_Npradps2 * rotorSpeed(:)' ...
    - parameters.rotors.axialInflowCoefficient_Nprad * max(axialAirspeed, 0);
thrustPerRotorSpeed = max(thrustPerRotorSpeed, ...
    parameters.rotors.thrustCoefficient_Npradps2 * parameters.rotors.speedMaximum_radps * 0.05);
inPlaneDragPerThrust = -parameters.rotors.inPlaneDragCoefficient_Nprad * inPlaneVelocity ./ ...
    thrustPerRotorSpeed;
forcePerThrust = axesBody + inPlaneDragPerThrust;
momentPerThrust = evtol.math.crossColumns(parameters.derived.rotorArmBody_m, forcePerThrust) ...
    - parameters.rotors.torqueToThrustRatio_m * axesBody .* parameters.rotors.spinDirection;
rotorColumns = [forcePerThrust([1, 3], :) / parameters.vehicle.mass_kg;
                parameters.derived.inverseInertia_1pkgm2 * momentPerThrust];
rotorColumns(:, disabledRotors) = 0;

coefficients = parameters.wing.coefficients;
airspeed = norm(velocityAirBody);
angleOfAttack = atan2(velocityAirBody(3), velocityAirBody(1));
loadScale = 0.5 * parameters.environment.airDensity_kgpm3 * airspeed^2 * ...
    parameters.wing.area_m2 * parameters.wing.coefficientScale;
span = parameters.wing.span_m;
chord = parameters.wing.meanChord_m;
forcePerElevator = loadScale * coefficients.liftElevator * [sin(angleOfAttack);
    -cos(angleOfAttack)];
momentPerSurface = loadScale * ...
    [span * coefficients.rollAileron,  0,                        span * coefficients.rollRudder;
                                0,                     chord * coefficients.pitchElevator,  0;
                                span * coefficients.yawAileron,   0, ...
                                    span * coefficients.yawRudder];
surfaceColumns = [zeros(2, 1), forcePerElevator / parameters.vehicle.mass_kg, zeros(2, 1);
                  parameters.derived.inverseInertia_1pkgm2 * momentPerSurface];

effectiveness = [rotorColumns, surfaceColumns];
end
