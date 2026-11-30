function DEL_res_k = DELResidualInitialStep_noKinematics( ...
        system, g_grav, q_0, q_1, g_0, g_rel_0, eta_0, u_0, qDot0, h, a)
    %% Compute the Residual for the first step in DEL integration
    % Index convention: Same as in literature; i.e., starting at 0
    arguments
        % Multibody system
        system  (1,1) elara.SystemSym

        % Gravity constant (numeric or symbolic)
        g_grav  (1,1)

        % Generalized coordinates at steps 0 and 1 (nDoF, 1)
        q_0     (:,1)
        q_1     (:,1)

        % Externally computed kinematic quantities
        g_0     (:,1) elara.SE3.Element
        g_rel_0 (:,1) elara.SE3.Element
        eta_0   (:,2) cell

        % Control input at the initial time (nInputs, 1)
        u_0     (:,1)

        % Vector of initial generalized velocities at t0
        qDot0   (:,1)

        % Time step
        h       (1,1)

        % Weighting factor in the generalized trapezoidal rule
        a       (1,1)
    end

    f = elara.internal.math.getSE3Functions(q_1);

    %% Jacobians, Mass and Input Matrix
    J_0 = system.computeGeomJacobianFast(q_0, g_rel_0);
    M_0 = system.computeMassMatrixFast(J_0);
    B_0 = system.computeInputMatrixFast(q_0, g_rel_0);

    %% Forces / EOM Term

    % Generalized forces (stress and dissipation)
    f_gen_0 = (1-a) * system.cSys .* (q_0 - system.qRef) ...
        + (1-a) * system.dSys .* (q_1 - q_0)/h;

    % Placeholder values for external forces
    f_frame_0_b_ext = zeros(6, system.nFrames);
    f_frame_0_s_ext = zeros(6, system.nFrames);

    % Get gravity and external spatial forces transformed to the body-fixed
    % frames
    f_frame_0_b = elara.dynamics.sym.bodyFixedFrameForces( ...
        system, g_0, f_frame_0_s_ext, g_grav);


    %% Evaluate DEL / Compute Residual
    DEL_res_0_C = cell(system.nFrames, 1);
    for iFrm = 1:system.nFrames
        % Overall frame forces
        f_frame_b_i = ...
            - h*(1-a)*f_frame_0_b_ext(:, iFrm) ...
            + h*(1-a)*f_frame_0_b{iFrm} ...
            + f.SE3.dcayInv(eta_0{iFrm,1}*h, eta_0{iFrm,2}*h).' * system.frames.MGen{iFrm} * vertcat(eta_0{iFrm,:});
        % Distribute node terms to coordinates
        for iB = 1:system.nFrames
            if ~isempty(J_0{iFrm,iB})
                if isempty(DEL_res_0_C{iB})
                    DEL_res_0_C{iB} = J_0{iFrm,iB}.' * f_frame_b_i;
                else
                    DEL_res_0_C{iB} = DEL_res_0_C{iB} + J_0{iFrm,iB}.' * f_frame_b_i;
                end
            end
        end
    end

    % Add input terms and initial momentum to coordinates
    for iFrm = 1:system.nFrames
        for iInput = 1:system.nInputs
            if ~isempty(B_0{iFrm, iInput})
                DEL_res_0_C{iFrm} = DEL_res_0_C{iFrm} - h*(1-a)*B_0{iFrm, iInput} * u_0(iInput);
            end
        end
        DEL_res_0_C{iFrm} = DEL_res_0_C{iFrm} - horzcat(M_0{iFrm,:}) * qDot0;
    end

    DEL_res_k = vertcat(DEL_res_0_C{:}) + h*f_gen_0;

    % Invert sign to be consistent with the standard form of the DEL equations
    %DEL_res_k = -DEL_res_k;
end
