function nextState = rungeKutta4Step(state, command, windNed, parameters, stepSize)
%RUNGEKUTTA4STEP Classic fourth-order step with the command held, then quaternion renormalization.
k1 = evtol.model.stateDerivative(state, command, windNed, parameters);
k2 = evtol.model.stateDerivative(state + 0.5 * stepSize * k1, command, windNed, parameters);
k3 = evtol.model.stateDerivative(state + 0.5 * stepSize * k2, command, windNed, parameters);
k4 = evtol.model.stateDerivative(state + stepSize * k3, command, windNed, parameters);
nextState = state + stepSize / 6 * (k1 + 2*k2 + 2*k3 + k4);
quaternionIndex = parameters.derived.stateIndex.quaternion;
nextState(quaternionIndex) = nextState(quaternionIndex) / norm(nextState(quaternionIndex));
end
