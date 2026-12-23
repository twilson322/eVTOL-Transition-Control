function cantAngles = alignedCantAngles(cantMagnitude, p)
%ALIGNEDCANTANGLES Cant signs chosen so each lift rotor's thrust yaw adds to its reaction-torque yaw.
%   Tilting rotors stay uncanted.
cantAngles = cantMagnitude * p.rotors.spinDirection .* sign(p.rotors.positionBody_m(1, :));
cantAngles(p.rotors.isTilting) = 0;
end
