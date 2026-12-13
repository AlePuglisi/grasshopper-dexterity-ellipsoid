function E_limbs = limb_ellipsoids(ROBOT, q, Q_lim)
%LIMB_ELLIPSOIDS Velocity manipulability ellipsoid core of each foot.
%   E_limbs = LIMB_ELLIPSOIDS(ROBOT, q) returns a 6x6xN array: each limb is
%   treated as a manipulator with a fixed root, E_i = J0_i*J0_i' with the
%   world-frame Jacobian J0_i = jacob0(q_i).
%   LIMB_ELLIPSOIDS(ROBOT, q, Q_lim) uses J0_i*Q_i, where Q_i is the block of
%   the joint velocity limits Q_lim belonging to limb i.
    N = numel(ROBOT);
    n = zeros(1, N);
    for i = 1:N
        n(i) = ROBOT(i).n;
    end
    if nargin < 3 || isempty(Q_lim)
        Q_lim = eye(sum(n));
    end
    E_limbs = zeros(6, 6, N);
    col = 0;
    for i = 1:N
        idx = col+1:col+n(i);
        J = ROBOT(i).jacob0(q(i, 1:n(i))) * Q_lim(idx, idx);
        E_limbs(:,:,i) = J * J.';
        col = col + n(i);
    end
end
