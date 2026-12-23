function [rotorSpeedRate, surfaceRate, tiltRate] = actuatorDerivative(rotorSpeed, surface, tilt, command, p)
%ACTUATORDERIVATIVE First-order motor, surface and tilt-servo dynamics with saturation and failures.
rotorSpeedCommand = min(max(command.rotorSpeed_radps(:)', p.rotors.speedMinimum_radps), p.rotors.speedMaximum_radps);
rotorSpeedRate = (rotorSpeedCommand - rotorSpeed(:)') / p.rotors.motorTimeConstant_s;
if isfield(p, 'activeFailure')
    stopped = p.activeFailure.rotorStopped;
    rotorSpeedRate(stopped) = -rotorSpeed(stopped) / p.rotors.failedSpinDownTimeConstant_s;
    rotorSpeedRate(p.activeFailure.rotorStuck) = 0;
end

surfaceCommand = min(max(command.surface_rad(:)', -p.surfaces.deflectionLimit_rad), p.surfaces.deflectionLimit_rad);
surfaceRate = (surfaceCommand - surface(:)') / p.surfaces.timeConstant_s;
surfaceRate = min(max(surfaceRate, -p.surfaces.rateLimit_radps), p.surfaces.rateLimit_radps);

tiltCommand = min(max(command.tilt_rad, p.tilt.angleLimits_rad(1)), p.tilt.angleLimits_rad(2));
tiltRate = (tiltCommand - tilt) / p.tilt.timeConstant_s;
tiltRate = min(max(tiltRate, -p.tilt.rateLimit_radps), p.tilt.rateLimit_radps);
end
