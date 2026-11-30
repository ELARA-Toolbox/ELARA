function f_frame_b = bodyFixedFrameForces(g, f_frame_s, system, g_grav)
    %% Compute gravity and external forces in body-fixed coordinates for all frames
    % g_grav is the scalar gravitational acceleration.
    %
    f_frame_b = zeros(6,system.nFrames);
    for iFrm = 1:system.nFrames
        f_frame_b(:, iFrm) = ...
            ... % External spatial forces
            + [
            g(1:3,1:3,iFrm).' * -f_frame_s(1:3,iFrm)
            g(1:3,1:3,iFrm).' * -f_frame_s(4:6,iFrm)
            ] ...
            ...% Gravity
            + g_grav * [
            system.frames.m_a(iFrm) * cross( system.frames.x_a(:, iFrm), g(1:3,1:3,iFrm).' * [0;0;1] )
            system.frames.m(iFrm) * g(1:3,1:3,iFrm).' * [0;0;1] 
            ];
    end
end
