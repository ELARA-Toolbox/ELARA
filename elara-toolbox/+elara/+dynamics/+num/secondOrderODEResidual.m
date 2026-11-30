function f = secondOrderODEResidual(t, q, q_dot, q_ddot, u, system, simPars) %#codegen
    %% Compute the full second-order ODE
    arguments (Input)
        % Integration time (from ode solver)
        t           (1,1) double

        % Configuration vector and its derivatives (nDoF, 1)
        q           (:,1) double
        q_dot       (:,1) double
        q_ddot      (:,1) double

        % Input vector
        u           (:,1) double

        system      (1,1) elara.abstract.System

        simPars     (1,1) elara.SimulationParameters
    end
    arguments (Output)
        f        (:,1) double
    end

    %% Relative Kinematics

    % Forward Kinematics and Jacobians
    [g, g_rel] = system.computeFwdKin(q);
    J = system.computeGeomJacobianFast(q, g_rel);

    % Compute absolute velocities
    eta = zeros(6,system.nFrames);
    for iFrm = 1:system.nFrames
        eta(:,iFrm) = J(:,:,iFrm) * q_dot;
    end
    % The equations of motion require only J_dot*q_dot, so use the
    % efficient acceleration-bias factorization instead of the full J_dot.
    J_bias = system.computeGeomJacobianAccelerationBiasMatrixFast( ...
        q, q_dot, eta, g_rel);


    %% Evaluate EOM

    % Generalized forces (stress, dissipation and system inputs)
    f_gen = system.cSys .* (q - system.qRef) ...
        + system.dSys .* q_dot ...
        - system.computeInputMatrixFast(q, g_rel) * u;

    % External frame forces from the environment
    f_frame_b = simPars.externalWrench_b.getCurrentWrench(system.nFrames, t);
    f_frame_s = simPars.externalWrench_s.getCurrentWrench(system.nFrames, t);

    % Get gravity and external spatial forces transformed to the body-fixed
    % frames
    f_frame_b = -f_frame_b + elara.dynamics.num.bodyFixedFrameForces(g, f_frame_s, system, simPars.g);

    % Compute sum of generalized forces
    for iFrm = 1:system.nFrames
        f_gen = f_gen + J(:,:,iFrm).' * (...
            ...% Frame forces
            + f_frame_b(:,iFrm)...
            ...% Coriolis Term
            + (system.frames.MGen(:,:,iFrm) * J_bias(:,:,iFrm) ...
            - elara.SE3.smallAd(eta(:,iFrm)).' * system.frames.MGen(:,:,iFrm) * J(:,:,iFrm)) * q_dot ...
            );
    end

    %% Assemble full second-order ODE
    M = system.computeMassMatrix(q);
    f = -(M*q_ddot + f_gen );

end
