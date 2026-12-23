function rateCommand = attitudeRateCommand(measuredQuaternion, referenceQuaternion, ...
    tiltGain_1ps, yawGain_1ps)
%ATTITUDERATECOMMAND Tilt-prioritized attitude control (Brescianini and D'Andrea, 2018). The error
%   rotation is split into a tilt part (moves the thrust axis) and a yaw part (about the thrust
%   axis), error = tilt * yaw, so a large heading error never distorts the thrust direction and the
%   two axes get separate gains. Returns the body-rate command in rad/s.
errorQuaternion = ...
    evtol.math.quaternionMultiply(evtol.math.quaternionConjugate(measuredQuaternion), ...
    referenceQuaternion);
w = errorQuaternion(1);
x = errorQuaternion(2);
y = errorQuaternion(3);
z = errorQuaternion(4);
yawPartNorm = max(sqrt(w^2 + z^2), eps);

tiltX = (w * x - y * z) / yawPartNorm;
tiltY = (w * y + x * z) / yawPartNorm;
yawZ = z / yawPartNorm;
shortestYawSign = 1 - 2 * (w < 0);

rateCommand = [2 * tiltGain_1ps * tiltX;
               2 * tiltGain_1ps * tiltY;
               2 * yawGain_1ps * shortestYawSign * yawZ];
end
