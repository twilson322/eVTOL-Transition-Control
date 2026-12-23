function [effectiveness, passiveLoads, lowerBound, ...
    upperBound] = equilibriumLinearSystem(airspeed, pitch, tilt, rotorSpeedGuess, parameters)
%EQUILIBRIUMLINEARSYSTEM Level-flight force and moment balance written as effectiveness*u +
%   passiveLoads = 0. u = [rotor thrusts (N); aileron; elevator; rudder (rad)]. Rows are [force (N);
%   moment (N m)] in body axes.
velocityAirBody = airspeed * [cos(pitch); 0; sin(pitch)];
gravityBody = parameters.vehicle.mass_kg * parameters.environment.gravity_mps2 * [-sin(pitch);
    0;
    cos(pitch)];
axesBody = evtol.model.rotorAxes(tilt, parameters);
axialAirspeed = velocityAirBody' * axesBody;

rotorMomentPerThrust = evtol.math.crossColumns(parameters.derived.rotorArmBody_m, axesBody) ...
    - parameters.rotors.torqueToThrustRatio_m * axesBody .* parameters.rotors.spinDirection;
rotorColumns = [axesBody .* parameters.rotors.thrustScale;
    rotorMomentPerThrust .* parameters.rotors.thrustScale];

[aeroForce, aeroMoment] = evtol.model.aerodynamicLoads(velocityAirBody, zeros(3, 1), ...
    zeros(3, 1), parameters);
surfaceColumns = zeros(6, 3);
for surfaceIndex = 1:3
    unitDeflection = zeros(3, 1);
    unitDeflection(surfaceIndex) = 1;
    [force, moment] = evtol.model.aerodynamicLoads(velocityAirBody, zeros(3, 1), unitDeflection, ...
        parameters);
    surfaceColumns(:, surfaceIndex) = [force - aeroForce; moment - aeroMoment];
end

inPlaneVelocity = velocityAirBody - axesBody .* axialAirspeed;
inPlaneDrag = -parameters.rotors.inPlaneDragCoefficient_Nprad * ...
    (inPlaneVelocity .* rotorSpeedGuess(:)');
inPlaneLoads = [sum(inPlaneDrag, 2);
    sum(evtol.math.crossColumns(parameters.derived.rotorArmBody_m, inPlaneDrag), 2)];

effectiveness = [rotorColumns, surfaceColumns];
passiveLoads = [aeroForce + gravityBody; aeroMoment] + inPlaneLoads;

[thrustMinimum, thrustMaximum] = evtol.trim.thrustLimits(axialAirspeed, parameters);
nominalScale = max(parameters.rotors.thrustScale, eps);
lowerBound = [thrustMinimum(:) ./ nominalScale(:); -parameters.surfaces.deflectionLimit_rad(:)];
upperBound = [thrustMaximum(:) ./ nominalScale(:);  parameters.surfaces.deflectionLimit_rad(:)];
end
