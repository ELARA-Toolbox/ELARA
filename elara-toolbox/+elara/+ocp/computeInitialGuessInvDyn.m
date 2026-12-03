function [q_init, q_dot_init, u_init, MBSim, qF, uF] = computeInitialGuessInvDyn(OCP, opts)
    %% Generate an OCP initial guess using inverse dynamics
    %
    % Method:
    % 1. Compute a static configuration and controls for the desired TCP
    %    position.
    % 2. Compute a smooth configuration trajectory from the initial to the
    %    final configuration.
    % 3. Compute the corresponding control trajectory by inverse dynamics.
    arguments
        OCP                     (1,1) elara.ocp.Problem

        % Run a forward simulation with the generated initial guess input 
        % trajectory and retain its results in MBSim.
        % Otherwise, MBSim contains the generated reference trajectory.
        opts.doForwardSim       (1,1) logical = false;

        % Return simulated coordinates and velocities as the initial guess.
        % Implies doForwardSim; controls always come from inverse dynamics.
        opts.useForwardSim      (1,1) logical = false;

        % Sample time used for trajectory generation, inverse dynamics,
        % and the optional forward simulation. It must divide the discretized
        % OCP horizon into an integer number of intervals.
        opts.h                  (1,1) double {mustBePositive,mustBeFinite} = OCP.h;

        % Method to compute inverse dynamics
        % DEL: With DEL/variational integrator (discrete-time)
        % ODE: With ODE (continuous-time)
        opts.invDynMethod       (1,1) string {mustBeMember(opts.invDynMethod, ["DEL", "ODE"])} = "DEL";

        opts.createDebugPlots   (1,1) logical = true;

        % Static-equilibrium objective weights used for each TCP waypoint:
        % [controls; coordinates; TCP position error]. Ignored if qF is set.
        opts.staticCostWeights  (3,1) double {mustBeFinite,mustBeNonnegative} = [1; 1e5; 1e8];

        % Workspace clearance in meters for the static TCP waypoint solves.
        % Ignored if qF is set.
        opts.staticSafetyMargin (1,1) double {mustBeFinite,mustBeNonnegative} = 0.02;
    end

    fprintf("\nGenerating initial guess.\n");
    tIGStart = tic;

    systemNum = OCP.systemNum;
    systemSym = OCP.systemSym;
    simPars = OCP.simPars;

    % Check if a TCP is set for the system
    if ~systemNum.indexTCPFrame
        warning('elara:MissingTCPFrame', ...
            "No TCP frame defined in the ELARA System object. Using last system frame as the TCP frame.")
        indexTCPFrame = systemNum.nFrames;
    else
        indexTCPFrame = systemNum.indexTCPFrame;
    end

    % A simulation object is only needed as a result/visualization
    % container and for the optional forward simulation.
    MBSim = OCP.getSimulationObject;

    if isempty(OCP.qF)
        OCP_stat = OCP;

        % Match the static TCP objective to the OCP's active TCP cost terms.
        useTCPObjective = OCP.finalCostActive(end) || OCP.runningCostActive(end);

        if ~isempty(OCP.x_TCP_waypoints)
            nWPts = size(OCP.x_TCP_waypoints,2);
            x_TCP_waypoints = OCP.x_TCP_waypoints;
        else
            nWPts = 1;
            x_TCP_waypoints = OCP.x_TCP_F;
        end
        qStat = zeros(systemNum.nDoF, nWPts);
        uStat = zeros(systemNum.nInputs, nWPts);

        for iWpt = 1:nWPts
            %% Compute an optimal static equilibrium
            OCP_stat.x_TCP_F = x_TCP_waypoints(:,iWpt);

            fprintf("Computing optimal steady-state configuration...\n\n");

            [qF, uF] = elara.ocp.computeStaticEquilibriumTCPPos(OCP_stat, ...
                "costWeights", opts.staticCostWeights, ...
                "useTCPObjective", useTCPObjective, ...
                "safetyMargin", opts.staticSafetyMargin);

            fprintf("\nComputation time static optimization: %f s\n\n", toc(tIGStart));
            disp("Computed static controls (N or Nm):")
            disp(uF.');

            gOptStatic = systemNum.computeFwdKin(qF);
            g_TCP = gOptStatic(:,:,indexTCPFrame)*systemNum.g_B_TCP;
            fprintf("Distance desired TCP position:     %.2e m\n", ...
                norm(OCP_stat.x_TCP_F - g_TCP(1:3, 4)));

            qStat(:,iWpt) = qF;
            uStat(:,iWpt) = uF;
        end

    else
        % Final configuration given instead of desired TCP position
        qStat = OCP.qF;
        uStat = zeros(systemNum.nInputs, 1);
    end
    qF = qStat(:,end);
    uF = uStat(:,end);


    %% Compute configuration trajectory

    % Simulation settings (inverse dynamics)
    % Include both interval endpoints so the final step can be evaluated
    % consistently.
    h_ID = opts.h;
    tEnd_ID = OCP.tout(end);
    nSteps_ID = round(tEnd_ID/h_ID);
    assert(nSteps_ID >= 1 && abs(nSteps_ID*h_ID - tEnd_ID) <= 8*eps(tEnd_ID), ...
        'elara:InvalidTimeGrid', ...
        "The initial-guess time step must divide the discretized OCP horizon.");
    tout_ID = linspace(0, tEnd_ID, nSteps_ID + 1).';

    if isempty(OCP.qDot0)
        qDot0 = zeros(systemNum.nDoF,1);
    else
        qDot0 = OCP.qDot0;
    end

    if isempty(OCP.qDotF)
        qDotF = zeros(systemNum.nDoF,1);
    else
        qDotF = OCP.qDotF;
    end

    if isempty(OCP.x_TCP_waypoints)
        qpts = [OCP.q0, qStat];
        qdpts = [qDot0, qDotF];

        tpts = [OCP.tout(1) + OCP.tPreAct; OCP.tout(end)-OCP.tPostAct];

        assert(tpts(1) >= tout_ID(1) && tpts(2) <= tout_ID(end) ...
            && tpts(1) < tpts(2), ...
            'elara:InvalidActuationInterval', ...
            "The pre- and post-actuation durations must be nonnegative and leave a positive trajectory interval.");
    else
        qpts = qStat;
        tpts = OCP.x_TCP_timepoints;
        qdpts = [];
    end
    [q_init, q_dot_init, q_ddot_init] = elara.internal.ocp.minJerkTrajectory( ...
        qpts, tpts, tout_ID, qdpts);


    if opts.createDebugPlots
        % Visualize the initial and final configurations
        MBSim.visualizeSystemConfig(OCP.q0, "figureName", "Vis. Initial Config");
        title("Initial Configuration")
        MBSim.visualizeSystemConfig(qF, "figureName", "Vis. Final Config");
        title("Final Configuration")
        elara.visualization.CoordinateFrame( ...
            elara.SE3.matrix(eye(3), OCP.x_TCP_F));


        % Plot the generated trajectory
        figure("Name", "Coordinates IG Interp. Trajectory", "NumberTitle", "off");
        tiledlayout("vertical");
        nexttile;
        plot(tout_ID, q_init);
        grid on;
        xlabel("time $t$ in s", "Interpreter", "latex");
        ylabel("$q$", "Interpreter", "latex");
        legend(arrayfun(@(x) sprintf("$q_{%d}$", x), 1:systemNum.nDoF), "Interpreter", "latex");
        xlim([tout_ID(1),tout_ID(end)]);

        nexttile;
        plot(tout_ID, q_dot_init);
        grid on;
        xlabel("time $t$ in s", "Interpreter", "latex");
        ylabel("$\dot{q}$", "Interpreter", "latex");
        legend(arrayfun(@(x) sprintf("$q_{%d}$", x), 1:systemNum.nDoF), "Interpreter", "latex");
        xlim([tout_ID(1),tout_ID(end)]);
    end

    %% Inverse Dynamics

    switch opts.invDynMethod
        case "DEL"
            [uInit_ID, solInfo] = elara.dynamics.num.inverseDynamicsDEL( ...
                systemNum, simPars, q_init, q_dot_init, h_ID, OCP.uMin, OCP.uMax);
        case "ODE"
            [uInit_ID, solInfo] = elara.dynamics.num.inverseDynamicsODE( ...
                systemNum, simPars, q_init, q_dot_init, q_ddot_init, tout_ID, OCP.uMin, OCP.uMax);
        otherwise
    end
    fprintf("Inverse dynamics residual norm: max = %e, mean = %e\n", max(abs(solInfo.resNorm)), mean(abs(solInfo.resNorm)));


    %% Forward simulation

    MBSim.Name = "Initial Guess";

    % Specify simulation parameters
    MBSim.parameters.tEnd  = tout_ID(end);
    MBSim.parameters.q0    = OCP.q0;
    MBSim.parameters.qDot0 = qDot0;

    % Initial-guess controls
    MBSim.parameters.uConst = [];
    MBSim.parameters.uSampleTimes  = tout_ID;
    MBSim.parameters.uSampleValues = uInit_ID;

    % Solver settings
    MBSim.integrator = elara.integration.VIBroyden;
    MBSim.integrator.h = h_ID;
    MBSim.integrator.JacobianIterationThreshold = 2;
    MBSim.integrator.tolerance = 1e-8;

    % Match DEL inverse dynamics, independently of which guess is returned.
    MBSim.integrator.useFirstOrderDissipation = false;

    if opts.doForwardSim || opts.useForwardSim
        MBSim = MBSim.simulateSystem;

        % VIBroyden already warns for status 0 and retains partial results.
        % A failed trajectory cannot be used as a full-horizon initial guess.
        if MBSim.results.simulationStatus == 0 && opts.useForwardSim
            error('elara:InitialGuessForwardSimulationFailed', ...
                'Forward simulation failed. Cannot use its trajectory as the initial guess.');
        elseif MBSim.results.simulationStatus == 2
            warning('elara:InitialGuessForwardSimulationRelaxedTolerance', ...
                'Forward simulation completed using relaxed solver tolerance (status 2).');
        end
    else
        MBSim.results = elara.SimulationResults.fromStateTrajectory( ...
            systemNum, tout_ID, q_init, q_dot_init);
    end

    if opts.useForwardSim
        q_init_HF     = MBSim.results.q;
        q_dot_init_HF = MBSim.results.q_dot;
        tout_HF       = MBSim.results.tout;

        % VI velocities describe outgoing intervals; the final one is NaN.
        % Extend the last interval velocity for the guess only, leaving the
        % raw simulation results unchanged. This also supports a single step.
        q_dot_init_HF(:,end) = q_dot_init_HF(:,end-1);
    else
        q_init_HF     = q_init;
        q_dot_init_HF = q_dot_init;
        tout_HF       = tout_ID;
    end

    %% Downsample results to OCP time step

    if OCP.h ~= h_ID
        u_init     = interp1(tout_ID, uInit_ID.', OCP.tout, 'pchip').';
        if opts.useForwardSim
            q_init     = interp1(tout_HF, q_init_HF.', OCP.tout, 'pchip').';
            q_dot_init = interp1(tout_HF, q_dot_init_HF.', OCP.tout, 'pchip').';
        else
            % Sample the reference itself, also when the two grids do not
            % share all OCP nodes.
            [q_init, q_dot_init] = elara.internal.ocp.minJerkTrajectory( ...
                qpts, tpts, OCP.tout, qdpts);
        end
    else
        u_init     = uInit_ID;
        q_init     = q_init_HF;
        q_dot_init = q_dot_init_HF;
    end

    fprintf("\nOverall computation time initial guess: %f s.\n\n", toc(tIGStart));
end
