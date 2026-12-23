function testTorqueFreeRigidBodyConservesMomentum()
%With no air, gravity or thrust, angular momentum in the world frame and rotational energy are
%constant.
parameters = evtol.defaultParameters();
parameters.environment.airDensity_kgpm3 = 1e-12;
parameters.environment.gravity_mps2 = 0;
parameters.rotors.speedMinimum_radps(:) = 0;
parameters.vehicle.inertia_kgm2 = [2.0, 0.1, -0.2; 0.1, 2.5, 0.05; -0.2, 0.05, 4.0];
parameters = evtol.deriveParameters(parameters);
index = parameters.derived.stateIndex;

state = zeros(parameters.derived.stateCount, 1);
state(index.quaternion) = evtol.math.eulerToQuaternion(0.3, -0.2, 1.0);
state(index.bodyRate) = [1.5; -0.7; 2.0];
command.rotorSpeed_radps = zeros(1, parameters.derived.rotorCount);
command.surface_rad = zeros(1, 3);
command.tilt_rad = 0;

inertia = parameters.vehicle.inertia_kgm2;
initialMomentum = evtol.math.quaternionToRotationMatrix(state(index.quaternion)) * inertia * ...
    state(index.bodyRate);
initialEnergy = 0.5 * state(index.bodyRate)' * inertia * state(index.bodyRate);
for step = 1:5000
    state = evtol.model.rungeKutta4Step(state, command, zeros(3, 1), parameters, 1e-3);
end
finalMomentum = evtol.math.quaternionToRotationMatrix(state(index.quaternion)) * inertia * ...
    state(index.bodyRate);
finalEnergy = 0.5 * state(index.bodyRate)' * inertia * state(index.bodyRate);
assert(norm(finalMomentum - initialMomentum) / norm(initialMomentum) < 1e-8, ...
    'angular momentum drifted');
assert(abs(finalEnergy - initialEnergy) / initialEnergy < 1e-8, 'rotational energy drifted');
end
