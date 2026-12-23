function [forceBody, momentBody, thrust, axialAirspeed] = rotorLoads(rotorSpeed, tiltAngle, ...
    velocityAirBody, bodyRate, parameters)
%ROTORLOADS Total rotor force and moment about the CG, including in-plane drag and reaction torque.
%   Each hub sees the CG air velocity plus bodyRate x arm, which is where rotor roll, pitch and yaw
%   damping comes from.
axesBody = evtol.model.rotorAxes(tiltAngle, parameters);
arm = parameters.derived.rotorArmBody_m;
hubVelocity = velocityAirBody + [bodyRate(2) * arm(3, :) - bodyRate(3) * arm(2, :);
                                 bodyRate(3) * arm(1, :) - bodyRate(1) * arm(3, :);
                                 bodyRate(1) * arm(2, :) - bodyRate(2) * arm(1, :)];
axialAirspeed = sum(hubVelocity .* axesBody, 1);
thrust = evtol.model.rotorThrust(rotorSpeed, axialAirspeed, parameters);

inPlaneVelocity = hubVelocity - axesBody .* axialAirspeed;
inPlaneDrag = -parameters.rotors.inPlaneDragCoefficient_Nprad * (inPlaneVelocity .* rotorSpeed(:)');
rotorForces = axesBody .* thrust + inPlaneDrag;

forceBody = sum(rotorForces, 2);
reactionTorque = -parameters.rotors.torqueToThrustRatio_m * ...
    (axesBody .* (parameters.rotors.spinDirection .* thrust));
momentBody = sum(evtol.math.crossColumns(arm, rotorForces) + reactionTorque, 2);
end
