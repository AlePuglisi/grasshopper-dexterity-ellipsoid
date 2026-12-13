function r_roots = limb_root_positions(ROBOT, T_base)
%LIMB_ROOT_POSITIONS Nx3 matrix of limb-root positions in the torso (base) frame.
%   T_base is the 4x4 pose of the torso in the world frame.
    N = numel(ROBOT);
    r_roots = zeros(N, 3);
    for i = 1:N
        T = T_base \ ROBOT(i).base.T;
        r_roots(i,:) = T(1:3,4).';
    end
end
