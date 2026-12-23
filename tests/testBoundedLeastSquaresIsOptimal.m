function testBoundedLeastSquaresIsOptimal()
%Checks the allocation solver against the KKT optimality conditions on random problems,
%and against the toolbox quadratic programming solver when one is installed.
rng(7);
for trial = 1:300
    rowCount = 5 + randi(9);
    variableCount = 3 + randi(9);
    matrix = [randn(rowCount, variableCount); 0.03 * eye(variableCount)];
    target = [3 * randn(rowCount, 1); zeros(variableCount, 1)];
    lower = -rand(variableCount, 1);
    upper = rand(variableCount, 1);
    [solution, ~, converged] = evtol.control.solveBoundedLeastSquares(matrix, target, lower, ...
        upper, randn(variableCount, 1));
    assert(converged, 'solver did not converge on trial %d', trial);
    assert(all(solution >= lower - 1e-12 & solution <= upper + 1e-12), ...
        'bounds violated on trial %d', trial);

    gradient = matrix' * (matrix * solution - target);
    tolerance = 1e-8 * max(1, norm(matrix' * target));
    interior = solution > lower + 1e-10 & solution < upper - 1e-10;
    assert(all(abs(gradient(interior)) < tolerance), ...
        'nonzero gradient on a free variable (trial %d)', trial);
    assert(all(gradient(solution <= lower + 1e-10) > -tolerance), ...
        'lower-bound multiplier has the wrong sign (trial %d)', trial);
    assert(all(gradient(solution >= upper - 1e-10) < tolerance), ...
        'upper-bound multiplier has the wrong sign (trial %d)', trial);

    referenceSolution = referenceQuadraticProgram(matrix, target, lower, upper);
    if ~isempty(referenceSolution)
        objective = @(x) norm(matrix * x - target)^2;
        assert(objective(solution) <= objective(referenceSolution) + ...
            1e-9 * max(1, objective(referenceSolution)), ...
            'worse than the reference solver on trial %d', trial);
    end
end
end

function solution = referenceQuadraticProgram(matrix, target, lower, upper)
solution = [];
hessian = matrix' * matrix;
linearTerm = -matrix' * target;
if exist('quadprog', 'file') == 2
    options = optimoptions('quadprog', 'Display', 'off');
    solution = quadprog(hessian, linearTerm, [], [], [], [], lower, upper, [], options);
elseif exist('qp', 'file') == 2
    solution = qp(zeros(size(lower)), hessian, linearTerm, [], [], lower, upper);
end
end
