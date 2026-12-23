function product = quaternionMultiply(left, right)
%QUATERNIONMULTIPLY Hamilton product of scalar-first quaternions.
product = [left(1)*right(1) - left(2)*right(2) - left(3)*right(3) - left(4)*right(4);
           left(1)*right(2) + left(2)*right(1) + left(3)*right(4) - left(4)*right(3);
           left(1)*right(3) - left(2)*right(4) + left(3)*right(1) + left(4)*right(2);
           left(1)*right(4) + left(2)*right(3) - left(3)*right(2) + left(4)*right(1)];
end
