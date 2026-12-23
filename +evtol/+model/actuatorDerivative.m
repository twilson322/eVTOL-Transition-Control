function [rotorSpeedRate, surfaceRate, tiltRate] = actuatorDerivative(rotorSpeed, surface, tilt, ...
    command, parameters)
%ACTUATORDERIVATIVE First-order motor, surface and tilt-servo dynamics with saturation and failures.
rotorSpeedCommand = min(max(command.rotorSpeed_radps(:)', parameters.rotors.speedMinimum_radps), ...
    parameters.rotors.speedMaximum_radps);
rotorSpeedRate = (rotorSpeedCommand - rotorSpeed(:)') / parameters.rotors.motorTimeConstant_s;
if isfield(parameters, 'activeFailure')
    stopped = parameters.activeFailure.rotorStopped;
    rotorSpeedRate(stopped) = -rotorSpeed(stopped) / parameters.rotors.failedSpinDownTimeConstant_s;
    rotorSpeedRate(parameters.activeFailure.rotorStuck) = 0;
end

surfaceCommand = min(max(command.surface_rad(:)', -parameters.surfaces.deflectionLimit_rad), ...
    parameters.surfaces.deflectionLimit_rad);
surfaceRate = (surfaceCommand - surface(:)') / parameters.surfaces.timeConstant_s;
surfaceRate = min(max(surfaceRate, -parameters.surfaces.rateLimit_radps), ...
    parameters.surfaces.rateLimit_radps);

tiltCommand = min(max(command.tilt_rad, parameters.tilt.angleLimits_rad(1)), ...
    parameters.tilt.angleLimits_rad(2));
tiltRate = (tiltCommand - tilt) / parameters.tilt.timeConstant_s;
tiltRate = min(max(tiltRate, -parameters.tilt.rateLimit_radps), parameters.tilt.rateLimit_radps);
end
