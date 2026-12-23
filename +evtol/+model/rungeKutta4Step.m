function nextState = rungeKutta4Step(state, command, windNed, p, stepSize)
%RUNGEKUTTA4STEP Classic fourth-order step with the command held, then quaternion renormalization.
k1 = evtol.model.stateDerivative(state, command, windNed, p);
k2 = evtol.model.stateDerivative(state + 0.5 * stepSize * k1, command, windNed, p);
k3 = evtol.model.stateDerivative(state + 0.5 * stepSize * k2, command, windNed, p);
k4 = evtol.model.stateDerivative(state + stepSize * k3, command, windNed, p);
nextState = state + stepSize / 6 * (k1 + 2*k2 + 2*k3 + k4);
quaternionIndex = p.derived.stateIndex.quaternion;
nextState(quaternionIndex) = nextState(quaternionIndex) / norm(nextState(quaternionIndex));
end
