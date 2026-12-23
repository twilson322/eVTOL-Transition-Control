function [effectiveness, passiveLoads, lowerBound, upperBound] = equilibriumLinearSystem(airspeed, pitch, tilt, rotorSpeedGuess, p)
%EQUILIBRIUMLINEARSYSTEM Level-flight force and moment balance written as effectiveness*u + passiveLoads = 0.
%   u = [rotor thrusts (N); aileron; elevator; rudder (rad)]. Rows are [force (N); moment (N m)] in body axes.
velocityAirBody = airspeed * [cos(pitch); 0; sin(pitch)];
gravityBody = p.vehicle.mass_kg * p.environment.gravity_mps2 * [-sin(pitch); 0; cos(pitch)];
axesBody = evtol.model.rotorAxes(tilt, p);
axialAirspeed = velocityAirBody' * axesBody;

rotorMomentPerThrust = evtol.math.crossColumns(p.derived.rotorArmBody_m, axesBody) ...
    - p.rotors.torqueToThrustRatio_m * axesBody .* p.rotors.spinDirection;
rotorColumns = [axesBody .* p.rotors.thrustScale; rotorMomentPerThrust .* p.rotors.thrustScale];

[aeroForce, aeroMoment] = evtol.model.aerodynamicLoads(velocityAirBody, zeros(3, 1), zeros(3, 1), p);
surfaceColumns = zeros(6, 3);
for surfaceIndex = 1:3
    unitDeflection = zeros(3, 1);
    unitDeflection(surfaceIndex) = 1;
    [force, moment] = evtol.model.aerodynamicLoads(velocityAirBody, zeros(3, 1), unitDeflection, p);
    surfaceColumns(:, surfaceIndex) = [force - aeroForce; moment - aeroMoment];
end

inPlaneVelocity = velocityAirBody - axesBody .* axialAirspeed;
inPlaneDrag = -p.rotors.inPlaneDragCoefficient_Nprad * (inPlaneVelocity .* rotorSpeedGuess(:)');
inPlaneLoads = [sum(inPlaneDrag, 2); sum(evtol.math.crossColumns(p.derived.rotorArmBody_m, inPlaneDrag), 2)];

effectiveness = [rotorColumns, surfaceColumns];
passiveLoads = [aeroForce + gravityBody; aeroMoment] + inPlaneLoads;

[thrustMinimum, thrustMaximum] = evtol.trim.thrustLimits(axialAirspeed, p);
nominalScale = max(p.rotors.thrustScale, eps);
lowerBound = [thrustMinimum(:) ./ nominalScale(:); -p.surfaces.deflectionLimit_rad(:)];
upperBound = [thrustMaximum(:) ./ nominalScale(:);  p.surfaces.deflectionLimit_rad(:)];
end
