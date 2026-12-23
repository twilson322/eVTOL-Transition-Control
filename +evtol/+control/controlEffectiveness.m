function effectiveness = controlEffectiveness(velocityAirBody, tilt, rotorSpeed, disabledRotors, p)
%CONTROLEFFECTIVENESS Change in [body x and z specific force; body angular acceleration]
%   per newton of rotor thrust and per radian of [aileron, elevator, rudder] deflection.
%   A thrust change needs a rotor speed change, which also changes the rotor's in-plane drag.
axesBody = evtol.model.rotorAxes(tilt, p);
axialAirspeed = velocityAirBody' * axesBody;
inPlaneVelocity = velocityAirBody - axesBody .* axialAirspeed;
thrustPerRotorSpeed = 2 * p.rotors.thrustCoefficient_Npradps2 * rotorSpeed(:)' ...
    - p.rotors.axialInflowCoefficient_Nprad * max(axialAirspeed, 0);
thrustPerRotorSpeed = max(thrustPerRotorSpeed, p.rotors.thrustCoefficient_Npradps2 * p.rotors.speedMaximum_radps * 0.05);
inPlaneDragPerThrust = -p.rotors.inPlaneDragCoefficient_Nprad * inPlaneVelocity ./ thrustPerRotorSpeed;
forcePerThrust = axesBody + inPlaneDragPerThrust;
momentPerThrust = evtol.math.crossColumns(p.derived.rotorArmBody_m, forcePerThrust) ...
    - p.rotors.torqueToThrustRatio_m * axesBody .* p.rotors.spinDirection;
rotorColumns = [forcePerThrust([1, 3], :) / p.vehicle.mass_kg;
                p.derived.inverseInertia_1pkgm2 * momentPerThrust];
rotorColumns(:, disabledRotors) = 0;

c = p.wing.coefficients;
airspeed = norm(velocityAirBody);
angleOfAttack = atan2(velocityAirBody(3), velocityAirBody(1));
loadScale = 0.5 * p.environment.airDensity_kgpm3 * airspeed^2 * p.wing.area_m2 * p.wing.coefficientScale;
span = p.wing.span_m;
chord = p.wing.meanChord_m;
forcePerElevator = loadScale * c.liftElevator * [sin(angleOfAttack); -cos(angleOfAttack)];
momentPerSurface = loadScale * [span * c.rollAileron,  0,                        span * c.rollRudder;
                                0,                     chord * c.pitchElevator,  0;
                                span * c.yawAileron,   0,                        span * c.yawRudder];
surfaceColumns = [zeros(2, 1), forcePerElevator / p.vehicle.mass_kg, zeros(2, 1);
                  p.derived.inverseInertia_1pkgm2 * momentPerSurface];

effectiveness = [rotorColumns, surfaceColumns];
end
