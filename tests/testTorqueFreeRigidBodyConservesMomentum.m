function testTorqueFreeRigidBodyConservesMomentum()
%With no air, gravity or thrust, angular momentum in the world frame and rotational energy are constant.
p = evtol.defaultParameters();
p.environment.airDensity_kgpm3 = 1e-12;
p.environment.gravity_mps2 = 0;
p.rotors.speedMinimum_radps(:) = 0;
p.vehicle.inertia_kgm2 = [2.0, 0.1, -0.2; 0.1, 2.5, 0.05; -0.2, 0.05, 4.0];
p = evtol.deriveParameters(p);
index = p.derived.stateIndex;

state = zeros(p.derived.stateCount, 1);
state(index.quaternion) = evtol.math.eulerToQuaternion(0.3, -0.2, 1.0);
state(index.bodyRate) = [1.5; -0.7; 2.0];
command.rotorSpeed_radps = zeros(1, p.derived.rotorCount);
command.surface_rad = zeros(1, 3);
command.tilt_rad = 0;

inertia = p.vehicle.inertia_kgm2;
initialMomentum = evtol.math.quaternionToRotationMatrix(state(index.quaternion)) * inertia * state(index.bodyRate);
initialEnergy = 0.5 * state(index.bodyRate)' * inertia * state(index.bodyRate);
for step = 1:5000
    state = evtol.model.rungeKutta4Step(state, command, zeros(3, 1), p, 1e-3);
end
finalMomentum = evtol.math.quaternionToRotationMatrix(state(index.quaternion)) * inertia * state(index.bodyRate);
finalEnergy = 0.5 * state(index.bodyRate)' * inertia * state(index.bodyRate);
assert(norm(finalMomentum - initialMomentum) / norm(initialMomentum) < 1e-8, 'angular momentum drifted');
assert(abs(finalEnergy - initialEnergy) / initialEnergy < 1e-8, 'rotational energy drifted');
end
