function conjugate = quaternionConjugate(quaternion)
%QUATERNIONCONJUGATE Inverse rotation of a unit scalar-first quaternion.
conjugate = [quaternion(1); -quaternion(2); -quaternion(3); -quaternion(4)];
end
