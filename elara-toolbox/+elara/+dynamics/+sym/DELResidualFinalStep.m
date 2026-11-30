function DEL_res_N = DELResidualFinalStep( ...
        system, g_grav, q_N0, q_N, u_N, qDotEnd, h, a)
    %% Compute Residual of DEL Equation
    arguments
        % Multibody system
        system  (1,1) elara.SystemSym

        % Gravity constant (numeric or symbolic)
        g_grav  (1,1)

        % Generalized coordinates at steps N-1 and N (nDoF, 1)
        q_N0    (:,1)
        q_N     (:,1)

        % Control input at the final step N (nInputs, 1)
        u_N       (:,1)

        % Generalized velocity at the end
        qDotEnd   (:,1)

        % Time step
        h       (1,1)

        % Weighting factor in the generalized trapezoidal rule
        a       (1,1)
    end

    %% Forward Kinematics and Jacobians
    [g_N, g_rel_N] = system.computeFwdKin(q_N);
    g_rel_N0 = system.computeJointTransformations(q_N0);

    % Compute absolute velocities
    eta_N0 = system.computeDiscreteAbsoluteVelocitiesFast(g_rel_N0, g_rel_N, h);

    %% Get residual
    DEL_res_N = elara.dynamics.sym.DELResidualFinalStep_noKinematics( ...
        system, g_grav, q_N0, q_N, g_N, g_rel_N, eta_N0, u_N, ...
        qDotEnd, h, a);
end
