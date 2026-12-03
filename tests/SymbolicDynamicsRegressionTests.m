function tests = SymbolicDynamicsRegressionTests
% Regressions for branched mass matrices and symbolic ODE interfaces.
tests = functiontests(localfunctions);
end

function setupOnce(~)
addpath(fullfile(elara.internal.getToolboxRootFolder, ...
    "examples", "example-systems"));
end

function testBranchedMassMatrixMatchesNumericSystem(testCase)
% A rigid fork has scalar zero coupling blocks; a flexible child also
% requires rectangular zero blocks between coordinates on separate branches.
for flexibleChild = [false, true]
    links = makeFork(flexibleChild);
    numericSystem = elara.SystemNum(links);
    symbolicSystem = elara.SystemSym(links);
    q = 0.1*(1:numericSystem.nDoF).';
    blocks = symbolicSystem.computeMassMatrix(q);
    actual = cell2mat(blocks);
    verifySize(testCase, actual, [numericSystem.nDoF, numericSystem.nDoF]);
    verifyEqual(testCase, actual, numericSystem.computeMassMatrix(q), ...
        'AbsTol', 1e-12);
end
end

function testSymbolicODEHelpersMatchNumericEquations(testCase)
% Compare independent numeric and symbolic mass-matrix/explicit equations.
% The symbolic helpers receive the input explicitly and gravity as a scalar.
definitions = {systemDef_planarNLinkPendulum("nLinks", 1), ...
    systemDef_rigid_robot, makeFork(false), makeFork(true)};
for iSystem = 1:numel(definitions)
    numericSystem = elara.SystemNum(definitions{iSystem});
    symbolicSystem = elara.SystemSym(definitions{iSystem});
    n = numericSystem.nDoF;
    m = numericSystem.nInputs;
    x = 0.1*sin((1:2*n).');
    u = (1:m).'/m;
    parameters = elara.SimulationParameters;
    parameters.g = 3.71;
    numericParameters = parameters;
    numericParameters.uConst = u;
    expectedMass = elara.dynamics.num.firstOrderMassMatrix(0, x, numericSystem);
    expectedRHS = elara.dynamics.num.firstOrderRHS( ...
        0, x, numericSystem, numericParameters);
    expectedDerivative = elara.dynamics.num.firstOrderDerivative( ...
        0, x, numericSystem, numericParameters);

    for type = ["double", "DM", "MX", "SX"]
        switch type
            case "double"
                xArgument = x;
                uArgument = u;
            case "DM"
                xArgument = casadi.DM(x);
                uArgument = casadi.DM(u);
            case "MX"
                xArgument = casadi.MX.sym('x', 2*n, 1);
                uArgument = casadi.MX.sym('u', m, 1);
            case "SX"
                xArgument = casadi.SX.sym('x', 2*n, 1);
                uArgument = casadi.SX.sym('u', m, 1);
        end
        mass = elara.dynamics.sym.firstOrderMassMatrix(xArgument, symbolicSystem);
        rhs = elara.dynamics.sym.firstOrderRHS( ...
            xArgument, symbolicSystem, parameters.g, uArgument);
        derivative = elara.dynamics.sym.firstOrderDerivative( ...
            xArgument, uArgument, symbolicSystem, parameters.g);
        if type == "MX" || type == "SX"
            % Expansion is also required by OCP solvers using expand=true.
            evaluate = casadi.Function('ode_helpers', ...
                {xArgument, uArgument}, {mass, rhs, derivative}).expand();
            [mass, rhs, derivative] = evaluate(x, u);
        end
        verifyEqual(testCase, full(mass), expectedMass, 'AbsTol', 1e-12);
        verifyEqual(testCase, full(rhs), expectedRHS, ...
            'AbsTol', 1e-10, 'RelTol', 1e-9);
        verifyEqual(testCase, full(derivative), expectedDerivative, ...
            'AbsTol', 1e-9, 'RelTol', 1e-8);
    end
end
end

function testODELinearSolverMatchesExpandedDynamicsAndJacobians(testCase)
% Numeric QR on the MX graph must agree with the default expanded equations,
% including derivatives used by the NLP solver.
system = elara.SystemSym(makeFork(false));
n = system.nDoF;
m = system.nInputs;
x = casadi.MX.sym('x', 2*n, 1);
u = casadi.MX.sym('u', m, 1);
defaultRHS = elara.dynamics.sym.firstOrderDerivative(x, u, system, 3.71);
qrRHS = elara.dynamics.sym.firstOrderDerivative(x, u, system, 3.71, ...
    "ODELinearSolver", "qr");
defaultFun = casadi.Function('default_ode', {x, u}, ...
    {defaultRHS, jacobian(defaultRHS, [x; u])}).expand();
qrFun = casadi.Function('qr_ode', {x, u}, ...
    {qrRHS, jacobian(qrRHS, [x; u])});
for scale = [0.1, 0.5]
    state = scale*sin((1:2*n).');
    input = scale*cos((1:m).');
    [expectedRHS, expectedJacobian] = defaultFun(state, input);
    [actualRHS, actualJacobian] = qrFun(state, input);
    verifyEqual(testCase, full(actualRHS), full(expectedRHS), ...
        'AbsTol', 1e-10, 'RelTol', 1e-9);
    verifyEqual(testCase, full(actualJacobian), full(expectedJacobian), ...
        'AbsTol', 1e-10, 'RelTol', 1e-9);
end
end

function testScalarGravityMatchesPendulumTorque(testCase)
% A unit-mass, unit-length link rotating about +y has U=-g*sin(q)/2.
system = elara.SystemNum(systemDef_planarNLinkPendulum("nLinks", 1));
q = 0.4;
h = 0.05;
a = 0.3;
[g, g_rel] = system.computeFwdKin(q);
eta = zeros(6, system.nFrames);
for gravity = [0, 3.71, 9.81]
    torque = -gravity*cos(q)/2;
    verifyEqual(testCase, elara.statics.num.residual(system, gravity, q, 0), ...
        torque, 'AbsTol', 1e-12);
    verifyEqual(testCase, elara.dynamics.num.DELResidual( ...
        system, gravity, q, q, q, 0, h, a), -h*torque, 'AbsTol', 1e-12);
    verifyEqual(testCase, elara.dynamics.num.DELResidualInitialStep_noKinematics( ...
        system, h, gravity, q, q, g, g_rel, eta, 0, 0, a), ...
        h*(1-a)*torque, 'AbsTol', 1e-12);
    verifyEqual(testCase, elara.dynamics.num.DELResidualFinalStep( ...
        system, h, gravity, q, q, 0, 0, a), -h*a*torque, 'AbsTol', 1e-12);
    verifyEqual(testCase, elara.dynamics.num.leftGeneralizedMomentum( ...
        system, h, gravity, q, q, g, eta, 0, a), ...
        h*(1-a)*torque, 'AbsTol', 1e-12);
    verifyEqual(testCase, elara.dynamics.num.rightGeneralizedMomentum( ...
        system, h, gravity, q, q, g, eta, 0, a), ...
        -h*a*torque, 'AbsTol', 1e-12);
end
end

function testSymbolicGravityMatchesPendulumTorque(testCase)
links = systemDef_planarNLinkPendulum("nLinks", 1);
system = elara.SystemSym(links);
numericSystem = elara.SystemNum(links);
q = 0.4;
h = 0.05;
a = 0.3;
mass = numericSystem.computeMassMatrix(q);
for type = ["MX", "SX"]
    if type == "MX"
        qArgument = casadi.MX.sym('q');
        gravityArgument = casadi.MX.sym('gravity');
    else
        qArgument = casadi.SX.sym('q');
        gravityArgument = casadi.SX.sym('gravity');
    end
    residuals = {
        elara.statics.sym.residual(system, gravityArgument, qArgument, 0)
        elara.dynamics.sym.DELResidual( ...
            system, gravityArgument, qArgument, qArgument, qArgument, 0, h, a)
        elara.dynamics.sym.DELResidualInitialStep( ...
            system, gravityArgument, qArgument, qArgument, 0, 0, h, a)
        elara.dynamics.sym.DELResidualFinalStep( ...
            system, gravityArgument, qArgument, qArgument, 0, 0, h, a)
        elara.dynamics.sym.firstOrderRHS([qArgument; 0], system, gravityArgument, 0)
        elara.dynamics.sym.firstOrderDerivative([qArgument; 0], 0, system, gravityArgument)
        };
    evaluate = casadi.Function('gravity_helpers', ...
        {qArgument, gravityArgument}, {vertcat(residuals{:})}).expand();
    for gravity = [0, 3.71, 9.81]
        torque = -gravity*cos(q)/2;
        expected = [torque; -h*torque; h*(1-a)*torque; -h*a*torque; ...
            0; -torque; 0; -torque/mass];
        verifyEqual(testCase, full(evaluate(q, gravity)), expected, 'AbsTol', 1e-12);
    end
end
end

function testBranchedOCPSolvesWithEveryDiscretization(testCase)
% With gravity off, the zero trajectory is an exact equilibrium and has
% globally minimal control effort. It must remain feasible on a fork.
discretizations = {elara.ocp.DiscretizationVI, ...
    elara.ocp.DiscretizationRK("RK2"), elara.ocp.DiscretizationRK("RK4"), ...
    elara.ocp.DiscretizationImplicitMidpoint};
for iMethod = 1:numel(discretizations)
    problem = makeProblem;
    problem.discretization = discretizations{iMethod};
    problem = problem.initSolver;
    nStates = problem.systemNum.nDoF;
    if problem.discretization.type == "ode"
        nStates = 2*nStates;
    end
    [states, inputs, ~, ~, stats] = problem.solve( ...
        zeros(nStates, problem.nSteps+1), ...
        zeros(problem.systemNum.nInputs, problem.nSteps+1));
    verifyTrue(testCase, stats.success, stats.return_status);
    verifyEqual(testCase, states, zeros(size(states)), 'AbsTol', 1e-8);
    verifyEqual(testCase, inputs, zeros(size(inputs)), 'AbsTol', 1e-8);
end
end

function testODELinearSolverInitializesAndSolvesWithoutExpansion(testCase)
% Exercise option forwarding through the public OCP API for node and spline
% controls, with derivatives evaluated by the NLP solver.
discretizations = {elara.ocp.DiscretizationRK("RK2"), ...
    elara.ocp.DiscretizationRK("RK4"), elara.ocp.DiscretizationImplicitMidpoint};
for iMethod = 1:numel(discretizations)
    for useSplines = [false, true]
        problem = makeProblem;
        problem.discretization = discretizations{iMethod};
        problem.useSplineInputs = useSplines;
        problem.nInputSplinePoints = 4;
        problem.nlpOptions.expand = false;
        problem = problem.initSolver("ODELinearSolver", "qr");
        nInputValues = problem.nSteps+1;
        if useSplines
            nInputValues = problem.nInputSplinePoints;
        end
        [states, inputs, ~, ~, stats] = problem.solve( ...
            zeros(2*problem.systemNum.nDoF, problem.nSteps+1), ...
            zeros(problem.systemNum.nInputs, nInputValues));
        verifyTrue(testCase, stats.success, stats.return_status);
        verifyEqual(testCase, states, zeros(size(states)), 'AbsTol', 1e-8);
        verifyEqual(testCase, inputs, zeros(size(inputs)), 'AbsTol', 1e-8);
    end
end
end

function testODELinearSolverIsIgnoredForDEL(testCase)
% A non-existent ODE solver must not be loaded by the variational branch.
problem = makeProblem;
problem = problem.initSolver("ODELinearSolver", "unused_for_DEL");
verifyNotEqual(testCase, problem.NLPSolver.name, "null");
end

function testShortOCPGridsReportSampleRequirements(testCase)
% Objective-component functions still evaluate derivatives when their costs
% are inactive. Reject insufficient grids clearly for direct and spline inputs.
for order = [2, 4]
    for useSplines = [false, true]
        problem = makeProblem;
        problem.finiteDifferenceOrder = order;
        problem.useSplineInputs = useSplines;
        problem.nInputSplinePoints = 4;
        problem.runningCostActive = false(5,1);
        minimumNodes = order + 2;
        problem.tEnd = problem.h*(minimumNodes-2);
        verifyError(testCase, @() problem.initSolver, 'elara:InsufficientSamples');

        % The exact minimum must still construct usable objective functions.
        problem.tEnd = problem.h*(minimumNodes-1);
        problem = problem.initSolver;
        nInputValues = problem.nSteps + 1;
        if useSplines
            nInputValues = problem.nInputSplinePoints;
        end
        objective = problem.evaluateObjectiveComponents( ...
            zeros(problem.systemNum.nDoF, problem.nSteps+1), ...
            zeros(problem.systemNum.nInputs, nInputValues));
        verifyEqual(testCase, objective, 0, 'AbsTol', 1e-12);
    end
end
end

function problem = makeProblem
problem = elara.ocp.Problem(makeFork(false));
problem.h = 0.25;
problem.tEnd = 0.75;
problem.q0 = zeros(problem.systemNum.nDoF,1);
problem.qDot0 = zeros(problem.systemNum.nDoF,1);
problem.qDotF = zeros(problem.systemNum.nDoF,1);
problem.simPars.g = 0;
problem.runningCostWeights = [1; 0; 0; 0; 0];
problem.runningCostActive = logical(problem.runningCostWeights);
problem.finalCostWeights = zeros(3,1);
problem.finalCostActive = false(3,1);
problem.nlpOptions = struct('print_time', false, ...
    'ipopt', struct('print_level', 0));
end

function links = makeFork(flexibleChild)
links = systemDef_planarNLinkPendulum("nLinks", 3, "d", 0.1);
links(3).parentLink = 1;
links(3).g_ref = elara.SE3.matrix(eye(3), [0.4; 0; 1]);
if flexibleChild
    beam = elara.FlexibleLink;
    beam.parentLink = 1;
    beam.jointAxis = [0; 1; 0; 0; 0; 0];
    beam.g_ref = links(3).g_ref;
    beam.L = 0.6;
    beam.nSegments = 2;
    beam.Ba = [eye(3); zeros(3)];
    beam.Bc = [zeros(3); eye(3)];
    beam.xiRef = repmat([0; 0; 0; 0; 0; 1], 1, beam.nSegments);
    links = [links(1:2); beam];
end
links(end).hasTCP = true;
end
