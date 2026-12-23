function axesBody = rotorAxes(tiltAngle, p)
%ROTORAXES Unit thrust direction of every rotor in the body frame (FRD).
%   Lift rotors point up (-z). Tilting rotors rotate from up (tilt 0) to forward (tilt pi/2).
%   Each axis is then canted sideways by rotors.cantAngle_rad (rotation about body x), which turns
%   part of the thrust into a yaw moment for rotors ahead of or behind the center of gravity.
axesBody = p.derived.verticalRotorAxes;
tilting = p.rotors.isTilting;
axesBody(1, tilting) = sin(tiltAngle);
axesBody(3, tilting) = -cos(tiltAngle);
verticalComponent = axesBody(3, :);
axesBody(2, :) = -p.derived.cantSine .* verticalComponent;
axesBody(3, :) = p.derived.cantCosine .* verticalComponent;
end
