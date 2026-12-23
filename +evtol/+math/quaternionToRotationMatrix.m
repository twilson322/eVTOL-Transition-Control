function rotationBodyToWorld = quaternionToRotationMatrix(quaternion)
%QUATERNIONTOROTATIONMATRIX Matrix that maps body-frame vectors into the NED world frame.
w = quaternion(1);
x = quaternion(2);
y = quaternion(3);
z = quaternion(4);
rotationBodyToWorld = [1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y);
                       2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x);
                       2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)];
end
