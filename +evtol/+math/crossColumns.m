function result = crossColumns(left, right)
%CROSSCOLUMNS Column-wise cross product of two 3xN arrays, faster than cross() in a loop.
result = [left(2,:).*right(3,:) - left(3,:).*right(2,:);
          left(3,:).*right(1,:) - left(1,:).*right(3,:);
          left(1,:).*right(2,:) - left(2,:).*right(1,:)];
end
