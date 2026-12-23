function axesBody = rotorAxes(tiltAngle, parameters)
%ROTORAXES Unit thrust direction of every rotor in the body frame (FRD).
%   Lift rotors point up (-z). Tilting rotors rotate from up (tilt 0) to forward (tilt pi/2).
%   Each axis is then canted sideways by rotors.cantAngle_rad (rotation about body x), which turns
%   part of the thrust into a yaw moment for rotors ahead of or behind the center of gravity.
axesBody = parameters.derived.verticalRotorAxes;
tilting = parameters.rotors.isTilting;
axesBody(1, tilting) = sin(tiltAngle);
axesBody(3, tilting) = -cos(tiltAngle);
verticalComponent = axesBody(3, :);
axesBody(2, :) = -parameters.derived.cantSine .* verticalComponent;
axesBody(3, :) = parameters.derived.cantCosine .* verticalComponent;
end
