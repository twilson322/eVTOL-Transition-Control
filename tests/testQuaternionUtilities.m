function testQuaternionUtilities()
%Euler round trip, orthonormal rotation matrices, and consistency between product and matrix forms.
rng(3);
for trial = 1:200
    roll = (rand - 0.5) * 2 * pi;
    pitch = (rand - 0.5) * 0.98 * pi;
    yaw = (rand - 0.5) * 2 * pi;
    quaternion = evtol.math.eulerToQuaternion(roll, pitch, yaw);
    assert(abs(norm(quaternion) - 1) < 1e-12);
    [rollBack, pitchBack, yawBack] = evtol.math.quaternionToEuler(quaternion);
    assert(norm(wrapAngle([roll, pitch, yaw] - [rollBack, pitchBack, yawBack])) < 1e-9, ...
        'Euler round trip failed');

    rotation = evtol.math.quaternionToRotationMatrix(quaternion);
    assert(norm(rotation' * rotation - eye(3)) < 1e-12 && abs(det(rotation) - 1) < 1e-12);
    expected = rotz(yaw) * roty(pitch) * rotx(roll);
    assert(norm(rotation - expected) < 1e-12, 'quaternion does not match the ZYX Euler rotation');

    vector = randn(3, 1);
    rotatedByProduct = evtol.math.quaternionMultiply(evtol.math.quaternionMultiply(quaternion, [0;
        vector]), evtol.math.quaternionConjugate(quaternion));
    assert(norm(rotatedByProduct(2:4) - rotation * vector) < 1e-12);
end
end

function angle = wrapAngle(angle)
angle = atan2(sin(angle), cos(angle));
end

function matrix = rotx(angle)
matrix = [1, 0, 0; 0, cos(angle), -sin(angle); 0, sin(angle), cos(angle)];
end

function matrix = roty(angle)
matrix = [cos(angle), 0, sin(angle); 0, 1, 0; -sin(angle), 0, cos(angle)];
end

function matrix = rotz(angle)
matrix = [cos(angle), -sin(angle), 0; sin(angle), cos(angle), 0; 0, 0, 1];
end
