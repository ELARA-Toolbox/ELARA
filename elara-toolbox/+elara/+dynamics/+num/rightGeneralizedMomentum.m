function p_k = rightGeneralizedMomentum(system, h, g_grav, q_k, q_k1, g_k1, eta_k, u_k1, a, f_frame_k1_b_ext, f_frame_k1_s_ext)
    %% Compute the (forced) "Right" Generalized Momentum p_k1
    % based on the forced discrete Legendre transform F+ L_d (q_k, q_k1)
    arguments
        system  (1,1) elara.abstract.System
        h       (1,1)
        % Gravity constant
        g_grav  (1,1) double {mustBeNonnegative,mustBeFinite}

        % Coordinates
        q_k     (:,1) double
        q_k1    (:,1) double

        % Externally computed kinematic quantities
        g_k1    (4,4,:) double
        eta_k   (6,:) double

        % Inputs at time instance t_k1
        u_k1

        % Weighting factor in the generalized trapezoidal rule
        a       (1,1) double

        % Applied external wrenches in body-fixed and spatial coordinates
        f_frame_k1_b_ext (6,:) double = zeros(6, system.nFrames);
        f_frame_k1_s_ext (6,:) double = zeros(6, system.nFrames);
    end

    g_rel_k1 = system.computeJointTransformations(q_k1);
    J_k1 = system.computeGeomJacobianFast(q_k1, g_rel_k1);

    % Frame forces
    f_frame_k1_b = -h*a * ( ...
        - f_frame_k1_b_ext ...
        + elara.dynamics.num.bodyFixedFrameForces(g_k1, f_frame_k1_s_ext, system, g_grav));

    % Generalized Forces (stresses, actuation and dissipation)
    f_gen_k1 = ...
        - h*a*system.cSys .* (q_k1 - system.qRef) ...
        -   a*system.dSys .* (q_k1 - q_k) ...
        + h*a*system.computeInputMatrixFast(q_k1, g_rel_k1) * u_k1;

    % Compute Momentum
    p_k = f_gen_k1;
    for iFrm = 1:system.nFrames
        p_k = p_k ...
            + J_k1(:,:,iFrm).' *( ...
            + elara.SE3.CoAd(elara.SE3.cay(eta_k(:,iFrm)*h)) * ...
            elara.SE3.dcayInv(eta_k(:,iFrm)*h).' * system.frames.MGen(:,:,iFrm) * eta_k(:,iFrm) ...
            + f_frame_k1_b(:, iFrm) ...
            );
    end
end
