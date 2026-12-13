function G = compute_grasp_matrix(r_roots, contacts)
%COMPUTE_GRASP_MATRIX Grasp matrix G (6 x 6N) of a multi-limbed robot, eq. (3.14).
%   G = COMPUTE_GRASP_MATRIX(r_roots, contacts): r_roots is the Nx3 matrix of
%   limb-root positions in the base frame (LIMB_ROOT_POSITIONS) and contacts
%   the 1xN logical contact mask (CHECK_CONTACT_LIMBS). A limb in contact
%   contributes the block [I 0; S(r) I], with S(r) the skew-symmetric matrix
%   of its root position r; a limb not in contact contributes zeros(6).
    N = size(r_roots, 1);
    G = zeros(6, 6*N);
    for i = 1:N
        if contacts(i)
            r = r_roots(i,:);
            S = [  0   -r(3)  r(2);
                  r(3)   0   -r(1);
                 -r(2)  r(1)   0  ];
            G(:, 6*i-5:6*i) = [eye(3), zeros(3); S, eye(3)];
        end
    end
end
