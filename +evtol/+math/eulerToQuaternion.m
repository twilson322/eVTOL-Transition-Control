function quaternion = eulerToQuaternion(roll, pitch, yaw)
%EULERTOQUATERNION Scalar-first quaternion from yaw-pitch-roll (ZYX) angles in radians.
cosRoll = cos(roll/2);
sinRoll = sin(roll/2);
cosPitch = cos(pitch/2);
sinPitch = sin(pitch/2);
cosYaw = cos(yaw/2);
sinYaw = sin(yaw/2);
quaternion = [cosRoll*cosPitch*cosYaw + sinRoll*sinPitch*sinYaw;
              sinRoll*cosPitch*cosYaw - cosRoll*sinPitch*sinYaw;
              cosRoll*sinPitch*cosYaw + sinRoll*cosPitch*sinYaw;
              cosRoll*cosPitch*sinYaw - sinRoll*sinPitch*cosYaw];
end
