function [res_N, eta_N0] = DELResidualFinalStep( ...
        system, h, g_grav, q_N0, q_N, u_N, qDotEnd, a, ...
        f_frame_N_b_ext, f_frame_N_s_ext)
    %% Compute Residual for the final step N-1 -> N
    arguments
        system  (1,1) elara.SystemNum

		% Time step
        h       (1,1) double

        % Gravity constant
        g_grav  (1,1) double

        q_N0    (:,1) double % Generalized coordinates at step N-1
        q_N     (:,1) double % Generalized coordinates at the final step N
        u_N     (:,1) double % Control input at the final step N

        qDotEnd (:,1) double % Final velocity

        % Weighting factor in the generalized trapezoidal rule
        a       (1,1) double

        % Optional external wrenches at the final step
        f_frame_N_b_ext (6,:) double = zeros(6, system.nFrames);
        f_frame_N_s_ext (6,:) double = zeros(6, system.nFrames);
    end

    % Forward kinematics for the final two steps (k = N-1, N)
    g_rel_N0 = system.computeJointTransformations(q_N0);
    [g_N, g_rel_N] = system.computeFwdKin(q_N);
    J_N = system.computeGeomJacobianFast(q_N, g_rel_N);

    % Final (continuous-time) momentum
    p_N = system.computeMassMatrixFast(J_N) * qDotEnd;

    % Velocities
    eta_N0 = system.computeDiscreteAbsoluteVelocitiesFast(g_rel_N0,  g_rel_N, h);

    % Frame forces at last step
    f_frame_N_b = -a*f_frame_N_b_ext ...
        + a*elara.dynamics.num.bodyFixedFrameForces(g_N, f_frame_N_s_ext, system, g_grav);

    % Generalized Forces (stresses, actuation and dissipation)
    f_gen_N = ...
        + a * system.cSys .* (q_N - system.qRef) ...
        + a * system.dSys .* (q_N - q_N0)/h ...
        - a * system.computeInputMatrixFast(q_N, g_rel_N) * u_N;
    
    % DEL Eqs. / Legendre transform at last step
    res_N = -h*f_gen_N - p_N;
    for iFrm = 1:system.nFrames
        res_N = res_N + J_N(:,:,iFrm).' * (...
            + elara.SE3.dcayInv(-eta_N0(:,iFrm)*h).' * system.frames.MGen(:,:,iFrm) * eta_N0(:,iFrm) ...
            - h*f_frame_N_b(:, iFrm) ...
            );
    end
end
