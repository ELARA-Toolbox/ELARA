# Solving Optimal-Control Problems

ELARA can efficiently solve optimal-control and trajectory-tracking problems for rigid-flexible systems and soft robots.
The full optimal-control workflow is handled by the `elara.ocp.Problem` class, which defines a fixed-horizon trajectory-optimization problem for an ELARA system. It brings together:

* the discretized dynamics and boundary conditions,
* the running and final costs,
* coordinate and input bounds, and
* optional workspace constraints.

These components are transcribed into a nonlinear program (NLP), and the configured solver is constructed through CasADi.

To use the optimal-control features, CasADi must be installed and available on the MATLAB path. Its availability can be checked with `elara.setup`.

## Problem Formulation

ELARA uses direct transcription: the continuous trajectory is represented by a finite number of decision variables, allowing the complete control problem to be handled by a standard nonlinear programming solver. Configurations or states are optimization variables at a set of time nodes, while controls are represented either by node variables or by B-spline control points. Schematically, the resulting problem is

$$
\begin{aligned}
\underset{z}{\mathrm{minimize}}\quad
&J(z)=\sum_{k=0}^{N-1} \ell(x_k,u_k,w)+\Phi(x_N,u_N,w),\\
\text{subject to}\quad
&c(z)=0,\qquad g(z)\leq 0,
\end{aligned}
$$

where $z$ collects all optimization variables, $\ell$ and $\Phi$ are the running and final costs, and $w$ denotes the user-selected cost weights. The discretization determines the numerical quadrature weights used to integrate the running costs. The constraints contain the discretized dynamics, boundaries, and bounds.

The variational discretization uses only configurations $q_k$ as state variables and imposes discrete Euler-Lagrange equations. ODE discretizations instead use

$$
x_k=\begin{bmatrix}q_k\\ \dot{q}_k\end{bmatrix}.
$$

The practical differences are described under [Choosing an OCP Discretization](ocp_discretization.md).

Detailed derivations are given in Chapter 5 of the dissertation listed under [Further Reading](index.md#further-reading).

## Minimal Workflow

This example moves a two-link planar robot between fixed configurations using a variational transcription:

```matlab
exampleFolder = fullfile(elara.internal.getToolboxRootFolder, ...
    "examples", "example-systems");
addpath(exampleFolder)

links = systemDef_planarNLinkPendulum("nLinks", 2, "d", 0);
problem = elara.ocp.Problem(links);

n = problem.systemNum.nDoF;
m = problem.systemNum.nInputs;

problem.tEnd = 1;
problem.h = 1e-2;
problem.q0 = [pi/2; 0];
problem.qDot0 = zeros(n,1);
problem.qF = [-pi/2; 0];
problem.qDotF = zeros(n,1);

problem.uMin = -25*ones(m,1);
problem.uMax =  25*ones(m,1);
problem.qMin = [-inf; -4];
problem.qMax = [ inf; 0.1];

problem.runningCostWeights = [0.5; 0; 0; 0; 0];
problem.runningCostActive = logical(problem.runningCostWeights);
problem.finalCostWeights = zeros(3,1);
problem.finalCostActive = logical(problem.finalCostWeights);

problem.discretization = elara.ocp.DiscretizationVI;

qInit = repmat(problem.q0, 1, problem.nSteps + 1);
uInit = zeros(m, problem.nSteps + 1);

problem = problem.initSolver;
[qSol, uSol, uDecision, sol, stats] = ...
    problem.solve(qInit, uInit);
```

The `Problem` class has value semantics, so the result of `initSolver` must be retained. The NLP graph is built during this call; consequently, the system, horizon, discretization, active cost terms, and constraints must be configured beforehand.

## Configuring the Horizon and Boundaries

Every transcription is defined on a uniform temporal mesh and may be supplemented with initial, final, and box constraints. The horizon settings `tEnd` and `h` determine the number and location of the transcription nodes:

$$
N=\mathrm{round}\left(\frac{t_{\mathrm{End}}}{h}\right),
\qquad t_k=kh,\quad k=0,\ldots,N.
$$

Ideally, `h` divides `tEnd`; otherwise the final node can differ slightly from the requested horizon.

Further properties are:

| Property | Meaning |
|---|---|
| `q0`, `qDot0` | Initial configuration and velocity. |
| `qF` | Optional final-configuration equality constraint. |
| `qDotF` | Optional final-velocity constraint; an empty value disables it. |
| `u0` | Optional fixed initial input for direct node-based control variables. |
| `qMin`, `qMax` | Coordinate bounds applied at all nodes. |
| `uMin`, `uMax` | Input bounds applied over the trajectory. |
| `x_TCP_F` | Desired final TCP position. |
| `addTCPFinalTimeConstraint` | Whether `x_TCP_F` is enforced as a final position equality rather than used only as a cost target. |

A final TCP orientation constraint is not currently implemented. The TCP is defined on one link before the problem is constructed. When no TCP is defined, supported TCP-related routines use the final system frame.

`problem.simPars` is the `elara.SimulationParameters` object used by the dynamics. Gravity is configured through `problem.simPars.g`; sampled inputs and external-wrench profiles are not transcribed into the current optimal-control model.

## Configuring the Cost

Running and final costs use a weight vector and a separate logical activation vector. Both should be set explicitly because the default activation masks are not inferred from the weights.
The activation vector defines which costs are included in the NLP when `initSolver` assembles it. Separating activation from the numerical weights allows the weights to be changed easily after assembly.

| Running cost index | Quantity integrated over time |
|---:|---|
| `1` | Squared norm of input `u` |
| `2` | Squared norm of input rate `u_dot` |
| `3` | Squared norm of input acceleration `u_ddot` |
| `4` | Squared norm of coordinate acceleration `q_ddot` |
| `5` | Squared TCP trajectory error |

| Final cost index | Quantity at `tEnd` |
|---:|---|
| `1` | Squared input norm |
| `2` | Squared coordinate norm |
| `3` | Squared TCP position error relative to `x_TCP_F` |

For example, define them as follows:

```matlab
problem.runningCostWeights = [1e-3; 1e-2; 0; 1e-4; 0];
problem.runningCostActive  = logical(problem.runningCostWeights);

problem.finalCostWeights = [0; 0; 1e5];
problem.finalCostActive  = logical(problem.finalCostWeights);
```

If running TCP tracking (index 5) is active, `x_TCP_traj` must contain a reference array with three rows and `nSteps + 1` columns. A point-to-point reference can be generated with:

```matlab
problem.x_TCP_F = [0.55; 0.30; 0.05];
problem.x_TCP_traj = ...
    elara.ocp.computeLinearReferenceTCPTrajectory(problem, ...
        "tPreAct", 0.1, "tPostAct", 0.1);
```

`finiteDifferenceOrder`, either `2` or `4`, controls derivatives used in the cost when they are obtained from node values.
NLP construction requires at least four time nodes for order `2` or six for order `4`; a shorter grid raises `elara:InsufficientSamples`. This requirement also applies when derivative costs are inactive, because their objective components are still constructed for evaluation.

## Parameterizing the Controls

The control trajectory can be represented either directly at every node or through a smaller set of smooth B-spline control points. With direct parameterization, the input at every time node is an NLP decision variable:

```matlab
problem.useSplineInputs = false;
uInit = zeros(problem.systemNum.nInputs, problem.nSteps + 1);
```

For long horizons, a B-spline can reduce the number of control decision variables and impose a smooth parameterization:

```matlab
problem.useSplineInputs = true;
problem.nInputSplinePoints = 30;
problem.inputSplineOrder = 3;

B = problem.getInputSplineBasisMatrix;
uNodeGuess = zeros(problem.systemNum.nInputs, ...
    problem.nSteps + 1);
uDecisionInit = (B \ uNodeGuess.').';
```

When splines are enabled, `solve` expects an `nInputs`-by-`nInputSplinePoints` matrix of control points. It returns both the evaluated node trajectory `uSol` and the optimized control points `uDecision`. The discretization evaluates the spline at intermediate dynamics stages as required.

Spline input bounds are enforced at the OCP nodes, except with implicit midpoint, which checks the midpoints and final node and can miss violations at other nodes. Bounds are not enforced continuously; when limits are strict, check the reconstructed input at the nodes and between them for overshoot.

## Choosing a Discretization and NLP Solver

Once the horizon, costs, and control parameterization have been configured, a transcription method is selected for the dynamics. The available choices are configured as follows:

```matlab
% Variational/DMOC transcription
problem.discretization = elara.ocp.DiscretizationVI;

% Or an ODE transcription
problem.discretization = elara.ocp.DiscretizationRK("RK4");
% problem.discretization = elara.ocp.DiscretizationImplicitMidpoint;
```

The CasADi graph and the selected NLP solver are then constructed with:

```matlab
problem.solver = "ipopt";  % Default; e.g., "sqpmethod"
problem.nlpOptions.expand = false;
problem = problem.initSolver( ...
    "useCasadiStepFunctions", true, ...
    "showDebugPlots", false);
```

`solver` is the name of an NLP solver plugin available in the installed CasADi build. `nlpOptions` is passed directly to that plugin, so the available options depend on the selected solver. `showDebugPlots` displays the constraint-Jacobian sparsity pattern. `useCasadiStepFunctions` can reduce repeated graph construction for the variational dynamics; the best choice depends on the problem.

For ODE discretizations, the `ODELinearSolver` name-value option selects the CasADi linear solver used to solve the mass-matrix system. It defaults to `"symbolicqr"` to support SX graph expansion, which is enabled by default. Other solvers may require `nlpOptions.expand = false`, for example:

```matlab
problem.discretization = elara.ocp.DiscretizationRK("RK4");
problem.nlpOptions.expand = false;
problem = problem.initSolver("ODELinearSolver", "qr");
```

The selected linear solver must be available in the installed CasADi build. `ODELinearSolver` is ignored for variational/DEL discretizations and is separate from the NLP solver's own linear-solver options.

Ipopt is used by default. Other CasADi-supported solvers, such as `sqpmethod`, may be selected when available. After changing `solver` or `nlpOptions`, the NLP must be rebuilt with `problem = problem.initSolver`. Its graph and solver memory can be released beforehand with `problem = problem.clearSolver`.

## Constructing Initial Guesses and Solving

The state initial guess depends on the discretization:

| Discretization type | `xInit` size |
|---|---|
| Variational | `nDoF`-by-`nSteps+1`, containing `q` |
| ODE | `2*nDoF`-by-`nSteps+1`, containing `[q; qDot]` |

Control initial guesses contain node values for direct parameterization and B-spline control points for spline parameterization.

For difficult point-to-point problems, `elara.ocp.computeInitialGuessInvDyn` constructs a smooth configuration trajectory and computes approximate controls with continuous- or discrete-time inverse dynamics:

```matlab
[qInit, qDotInit, uNodeInit, simInitialGuess] = ...
    elara.ocp.computeInitialGuessInvDyn(problem, ...
        "invDynMethod", "ODE", ...
        "createDebugPlots", false);
```

The helper can target `qF`, a final TCP position, or configured TCP waypoints. Its optional higher-resolution trajectory generation and forward-simulation settings are illustrated in the examples and described in the source comments.
Trajectories are evaluated on the requested grid, so pre- and post-actuation durations need not align with its nodes. A custom inverse-dynamics step `h` must divide the discretized OCP horizon.

The forward-simulation options `doForwardSim` and `useForwardSim` both default to `false` and replace `doIDForwardSim`:

| `doForwardSim` | `useForwardSim` | Forward simulation | Returned coordinate and velocity guess |
|---|---|---|---|
| `false` | `false` | Skipped | Generated reference |
| `true` | `false` | Performed | Generated reference |
| `false` or `true` | `true` | Performed | Simulated trajectory |

The helper always returns an `elara.Simulation` object on successful calls. Without a forward simulation, its results are populated with `SimulationResults.fromStateTrajectory` on the inverse-dynamics grid; `simulationStatus` remains `0` (not simulated), and solver diagnostics are empty. When a simulation runs, the object retains its simulation results even if the reference is used as the guess. Both simulated modes use second-order dissipation, matching DEL inverse dynamics. Controls always come from inverse dynamics, and returned guesses use the OCP grid.

A failed simulation (status `0`) issues `elara:IntegrationFailed`; if `useForwardSim` is `true`, it also raises `elara:InitialGuessForwardSimulationFailed` instead of returning a partial guess. Status `1` is success. Status `2` issues `elara:InitialGuessForwardSimulationRelaxedTolerance` in either simulated mode. For a simulated velocity guess, the undefined final VI velocity is filled with the last interval's velocity before interpolation; the raw simulation results retain their final `NaN`.

The static configuration search has its own objective weights, independent of the trajectory's running and final costs. Set `staticCostWeights` to a three-element vector ordered as `[controls; coordinates; TCP position error]`. The default is `[1; 1e5; 1e8]`. For example:

```matlab
[qInit, qDotInit, uNodeInit] = elara.ocp.computeInitialGuessInvDyn( ...
    problem, "staticCostWeights", [1e-6; 1e-3; 1e2], ...
    "invDynMethod", "ODE", "createDebugPlots", false);
```

The same weights apply to each static TCP waypoint; they are unused when `qF` is supplied. During initial-guess generation, the static TCP objective is enabled when either `problem.finalCostActive(3)` or `problem.runningCostActive(5)` is true.

To solve a static problem directly, use `elara.ocp.computeStaticEquilibriumTCPPos(problem, "costWeights", weights)`. The TCP objective is enabled by default, independently of the OCP cost activation flags. Pass `"useTCPObjective", false` to omit the TCP objective; a configured final TCP position constraint remains enforced. These problems can have multiple local minima, so reducing a regularization weight alone does not guarantee a better initial configuration.

Static-equilibrium solves enforce workspace constraints at all system frames and, when a TCP is defined, at its offset position as well. The clearance from workspace boundaries and obstacles defaults to `0.02` m. Set `"safetyMargin", margin` in `computeStaticEquilibriumTCPPos`, or `"staticSafetyMargin", margin` in `computeInitialGuessInvDyn`, to change it; the margin must be finite and nonnegative. The latter option applies to each static waypoint solve and is unused when `qF` is supplied. It does not impose clearance along the interpolated initial-guess trajectory. When no TCP is defined, both helpers use the final system frame for TCP targets and issue `elara:MissingTCPFrame`, as do `initSolver` and `elara.ocp.plot.TCPTrajectory`.

The returned node input can be converted to the active control parameterization as follows:

```matlab
if problem.useSplineInputs
    B = problem.getInputSplineBasisMatrix;
    uDecisionInit = (B \ uNodeInit.').';
else
    uDecisionInit = uNodeInit;
end
```

For an ODE transcription, the coordinate and velocity guesses are stacked before solving:

```matlab
xInit = [qInit; qDotInit];
[xSol, uSol, uDecision, sol, stats] = ...
    problem.solve(xInit, uDecisionInit);
n = problem.systemNum.nDoF;
qSol = xSol(1:n,:);
qDotSol = xSol(n+1:end,:);
```

### Solver Warm-Start

A related problem with compatible NLP variable and constraint dimensions can be warm-started from a previous CasADi solution containing `x`, `lam_x`, and `lam_g`:

```matlab
[xSol, uSol, uDecision] = problem.solve( ...
    xInit, uDecisionInit, "solWarmStart", sol);
```

## Workspace Constraints

In the optimal control framework, it is possible to incorporate workspace constraints into the OCP; for example, obstacles that must be avoided by the system.
Such geometric point constraints are added when the system frames or TCP need to remain inside or outside selected regions. These regions are represented by axis-aligned or rotated boxes in `elara.Workspace`:

* Type `0` defines an obstacle whose interior must be avoided.
* Type `1` defines an allowed workspace interior.

The workspace is configured before `initSolver` because its constraints are built into the NLP graph. After changing the workspace, clear and rebuild the solver with `problem = problem.clearSolver` followed by `problem = problem.initSolver`.

```matlab
problem.workspace = elara.Workspace;
problem.workspace = problem.workspace.addBoxSideLengths( ...
    [0.35; 0.10; 1.00], ...   % center
    zeros(1,3), ...           % Euler angles
    [0.25, 0.30, 0.30], ...   % side lengths
    0);                       % obstacle
```

The constraints use smooth signed-distance approximations, which provide the gradient-based solver with a differentiable measure of whether a point lies inside or outside a box. They are imposed at the transcription nodes on every system-frame origin and on the TCP when one is defined. They do not represent the volume between frame origins. When these pointwise checks are insufficient, use a finer beam discretization or a suitable safety margin. Workspace constraints can substantially increase NLP construction time and solver convergence time.

The boxes can be inspected before solving with `problem.workspace.visualize`.

## Diagnosing and Post-Processing a Solution

Initial guesses and optimized trajectories can be checked through the same residual and objective functions used to construct the NLP. The following methods are available before and after `solve`:

```matlab
problem.plotConstraintResiduals(xInit, uDecisionInit);
[J, runningComponents, finalComponents] = ...
    problem.evaluateObjectiveComponents(xInit, uDecisionInit);

elara.ocp.plot.coordinatesInputs(problem, qSol, uSol, ...
    "plotDerivatives", true, ...
    "q_dot", qDotSol);
```

For TCP tracking, `elara.ocp.plot.TCPTrajectory(problem, qSol)` is available. Constraint residuals and objective components can be evaluated only after `initSolver` because they use functions generated during NLP construction.

A configuration trajectory can be converted into standard simulation results so that the plotting and animation tools can be reused:

```matlab
sim = problem.getSimulationObject;
sim.Name = "Optimization";
sim.results = elara.SimulationResults.fromStateTrajectory( ...
    problem.systemNum, problem.tout, qSol, qDotSol);

sim.drawSnapshots;
sim.animateSimResults;
```

For a variational solution, the first output of `solve` is already `qSol`. When the velocity argument is omitted, it is estimated by `fromStateTrajectory` using finite differences, which require uniformly spaced sample times within the tolerance described under [Visualizing Systems and Results](visualization.md#plotting-optimal-control-data). Supply velocities explicitly for nonuniform trajectories.

> **Note regarding model consistency:** `problem.links`, `problem.systemNum`, and `problem.systemSym` are assembled as separate values and are not synchronized after construction. The `Problem` must therefore be reconstructed after changing link or system parameters.

## Related Examples

The supplied examples cover increasingly detailed optimal-control workflows:

* `optimal_control_planar_robot.m` — final configuration, coordinate bounds, and VI/RK4 comparison.
* `optimal_control_rigid_robot.m` — TCP tracking, obstacle avoidance, B-spline inputs, and VI/RK2 comparison.
* `optimal_control_continuum_manipulator.m` — tendon actuation, inverse-dynamics initial guess, and VI transcription.

They can be used as templates for combining the settings introduced above.

See also [Defining Multibody Systems](system_definition.md), [Choosing an OCP Discretization](ocp_discretization.md), and [Visualizing Systems and Results](visualization.md).
