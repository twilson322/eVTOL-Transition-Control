function [stateRate, specificForceBody, extra] = stateDerivative(state, command, windNed, ...
    parameters)
%STATEDERIVATIVE Rigid-body 6-DOF dynamics (NED position, NED velocity, body-to-NED quaternion,
%   body rates) plus actuator states. specificForceBody is what an ideal accelerometer reads.
index = parameters.derived.stateIndex;
velocityNed = state(index.velocity);
quaternion = state(index.quaternion);
bodyRate = state(index.bodyRate);
rotorSpeed = state(index.rotorSpeed);
surface = state(index.surface);
tilt = state(index.tilt);

rotationBodyToWorld = evtol.math.quaternionToRotationMatrix(quaternion);
velocityAirBody = rotationBodyToWorld' * (velocityNed - windNed);

[rotorForce, rotorMoment, thrust] = evtol.model.rotorLoads(rotorSpeed, tilt, velocityAirBody, ...
    bodyRate, parameters);
[aeroForce, aeroMoment, airData] = evtol.model.aerodynamicLoads(velocityAirBody, bodyRate, ...
    surface, parameters);
forceBody = rotorForce + aeroForce;
momentBody = rotorMoment + aeroMoment;

specificForceBody = forceBody / parameters.vehicle.mass_kg;
accelerationNed = rotationBodyToWorld * specificForceBody + [0;
    0;
    parameters.environment.gravity_mps2];

inertia = parameters.vehicle.inertia_kgm2;
angularMomentum = inertia * bodyRate;
gyroscopicMoment = [bodyRate(2)*angularMomentum(3) - bodyRate(3)*angularMomentum(2);
                    bodyRate(3)*angularMomentum(1) - bodyRate(1)*angularMomentum(3);
                    bodyRate(1)*angularMomentum(2) - bodyRate(2)*angularMomentum(1)];
angularAcceleration = parameters.derived.inverseInertia_1pkgm2 * (momentBody - gyroscopicMoment);

w = quaternion(1);
x = quaternion(2);
y = quaternion(3);
z = quaternion(4);
quaternionRate = 0.5 * [-x*bodyRate(1) - y*bodyRate(2) - z*bodyRate(3);
                         w*bodyRate(1) + y*bodyRate(3) - z*bodyRate(2);
                         w*bodyRate(2) + z*bodyRate(1) - x*bodyRate(3);
                         w*bodyRate(3) + x*bodyRate(2) - y*bodyRate(1)];

[rotorSpeedRate, surfaceRate, tiltRate] = evtol.model.actuatorDerivative(rotorSpeed, surface, ...
    tilt, command, parameters);

stateRate = [velocityNed; accelerationNed; quaternionRate; angularAcceleration; ...
             rotorSpeedRate(:); surfaceRate(:); tiltRate];

if nargout > 2
    extra.thrust_N = thrust;
    extra.airData = airData;
    extra.angularAcceleration_radps2 = angularAcceleration;
    extra.velocityAirBody_mps = velocityAirBody;
end
end
