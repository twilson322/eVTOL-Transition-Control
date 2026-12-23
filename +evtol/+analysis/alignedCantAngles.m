function cantAngles = alignedCantAngles(cantMagnitude, parameters)
%ALIGNEDCANTANGLES Cant signs chosen so each lift rotor's thrust yaw adds to its reaction-torque
%   yaw. Tilting rotors stay uncanted.
cantAngles = cantMagnitude * parameters.rotors.spinDirection .* ...
    sign(parameters.rotors.positionBody_m(1, :));
cantAngles(parameters.rotors.isTilting) = 0;
end
