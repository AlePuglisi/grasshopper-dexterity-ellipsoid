function [E_base, Ja] = compute_base_ellipsoid(ROBOT, q, G, T_base, Q_lim)
%COMPUTE_BASE_ELLIPSOID Core of the absolute base velocity manipulability ellipsoid.
%   [E_base, Ja] = COMPUTE_BASE_ELLIPSOID(ROBOT, q, G, T_base) returns the
%   6x6 core E_base = Ja*Ja' of the ellipsoid v'*inv(E_base)*v = 1 of the
%   torso twist v (eq. 3.21), expressed in the base frame, and the Jacobian
%   Ja mapping all joint velocities to the torso twist (eq. 3.19).
%   E_base(1:3,1:3) is the core of the translational ellipsoid (ATBVME).
%   q is the N x n joint matrix (one row per limb), G the grasp matrix
%   (COMPUTE_GRASP_MATRIX) and T_base the 4x4 torso pose.
%
%   COMPUTE_BASE_ELLIPSOID(..., Q_lim) scales the joint velocities by the
%   diagonal matrix of joint velocity limits Q_lim (eq. 3.26), ordered like
%   ROBOT (all the joints of limb 1, then limb 2, ...). Default: identity.
%
%   For a limb in contact the foot is fixed, so the torso moves opposite to
%   the foot relative to the root (eq. 3.16):
%       J_i = -blkdiag(R', R') * jacobe(q_i),  R = rotation of inv(T_foot)*T_base
%   (blkdiag(R', R') is tr2jac(inv(T_foot)*T_base) in the Robotics Toolbox).
%   Then Ja = (J' * pinv(G))' with J = blkdiag(J_1, ..., J_N) * Q_lim.
    N = numel(ROBOT);
    n = zeros(1, N);
    for i = 1:N
        n(i) = ROBOT(i).n;
    end
    if nargin < 5 || isempty(Q_lim)
        Q_lim = eye(sum(n));
    end
    contacts = check_contact_limbs(ROBOT);

    J = zeros(6*N, sum(n));
    col = 0;
    for i = 1:N
        if contacts(i)
            qi = q(i, 1:n(i));
            T_foot_base = ROBOT(i).fkine(qi).T \ T_base;
            R = T_foot_base(1:3,1:3);
            J(6*i-5:6*i, col+1:col+n(i)) = -blkdiag(R.', R.') * ROBOT(i).jacobe(qi);
        end
        col = col + n(i);
    end
    J = J * Q_lim;

    Ja = (J.' * pinv(G)).';
    E_base = Ja * Ja.';
end
