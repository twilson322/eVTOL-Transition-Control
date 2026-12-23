function [roll, pitch, yaw] = quaternionToEuler(quaternion)
%QUATERNIONTOEULER Yaw-pitch-roll (ZYX) angles in radians from a scalar-first quaternion.
w = quaternion(1); x = quaternion(2); y = quaternion(3); z = quaternion(4);
roll = atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y));
pitch = asin(max(-1, min(1, 2*(w*y - z*x))));
yaw = atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z));
end
