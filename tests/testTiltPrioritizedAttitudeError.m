function testTiltPrioritizedAttitudeError()
%A pure heading error commands only yaw rate, a pure tilt error commands no yaw rate, and rotating
%the reference about its own thrust axis leaves the tilt command exactly unchanged, which is the
%point of tilt prioritization.
tiltGain = 5;
yawGain = 1;
level = evtol.math.eulerToQuaternion(0, 0, 0);

headingOnly = evtol.control.attitudeRateCommand(level, ...
    evtol.math.eulerToQuaternion(0, 0, deg2rad(120)), tiltGain, yawGain);
assert(norm(headingOnly(1:2)) < 1e-12, 'heading error leaked into the tilt command');
assert(headingOnly(3) > 0, 'positive heading error must command positive yaw rate');

tiltAxis = [0.8; -0.6; 0];
tiltAngle = deg2rad(12);
pureTilt = [cos(tiltAngle / 2); sin(tiltAngle / 2) * tiltAxis];
tiltOnly = evtol.control.attitudeRateCommand(level, pureTilt, tiltGain, yawGain);
assert(abs(tiltOnly(3)) < 1e-12, 'tilt error leaked into the yaw command');
assert(norm(tiltOnly(1:2) / norm(tiltOnly(1:2)) - tiltAxis(1:2)) < 1e-12, ...
    'tilt command is not about the error axis');

measured = evtol.math.eulerToQuaternion(deg2rad(3), deg2rad(2), deg2rad(40));
reference = evtol.math.eulerToQuaternion(deg2rad(8), deg2rad(-4), deg2rad(40));
headingChange = deg2rad(-140);
referenceSameThrustAxis = evtol.math.quaternionMultiply(reference, [cos(headingChange / 2);
    0;
    0;
    sin(headingChange / 2)]);
withoutHeadingError = evtol.control.attitudeRateCommand(measured, reference, tiltGain, yawGain);
withHeadingError = evtol.control.attitudeRateCommand(measured, referenceSameThrustAxis, ...
    tiltGain, yawGain);
assert(norm(withHeadingError(1:2) - withoutHeadingError(1:2)) < 1e-12, ...
    'a heading error changed the tilt command');
end
