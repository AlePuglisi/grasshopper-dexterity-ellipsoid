function q = solve_limb_ik(limb, T_target, q0, mask)
%SOLVE_LIMB_IK Numerical inverse kinematics of one limb, started from q0.
%   q = SOLVE_LIMB_IK(limb, T_target, q0, mask) calls the Robotics Toolbox
%   ikine (Levenberg-Marquardt) and stops with an error if it fails, instead
%   of silently returning an empty solution.
    q = limb.ikine(T_target, 'q0', q0, 'mask', mask);
    if isempty(q)
        error('bme:ik', ['Inverse kinematics failed for limb %s: the requested ' ...
            'motion is probably out of reach.'], limb_label(limb));
    end
end
