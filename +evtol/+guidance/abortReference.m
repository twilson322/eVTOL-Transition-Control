function reference = abortReference(time, abortState, parameters)
%ABORTREFERENCE Contingency guidance after a detected rotor failure: decelerate along the current
%   heading from the speed at detection to hover, then hold that point at mission altitude.
%   Speed follows v = v0 (1 - x)^2 over x in [0, 1]. Deceleration starts at its largest value and
%   fades to zero, so right after a propulsion loss the vehicle is asked to slow down (drag and
%   nose-up attitude can do that) rather than to hold speed with thrust it no longer has.
heading = abortState.heading_rad;
direction = [cos(heading); sin(heading); 0];
initialSpeed = abortState.forwardSpeed_mps;
duration = max(2 * initialSpeed / parameters.control.abortDeceleration_mps2, 1e-6);
progress = min(max((time - abortState.time_s) / duration, 0), 1);

speed = initialSpeed * (1 - progress)^2;
deceleration = 2 * initialSpeed * (1 - progress) / duration * (progress < 1);
distance = initialSpeed * duration * (progress - progress^2 + progress^3 / 3);

reference.positionNed_m = [abortState.positionNed_m(1:2);
    -parameters.mission.altitude_m] + distance * direction;
reference.velocityNed_mps = speed * direction;
reference.accelerationNed_mps2 = -deceleration * direction;
reference.heading_rad = heading;
reference.forwardSpeed_mps = speed;
end
