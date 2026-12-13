function q_new = move_limb(ROBOT, q, index, dp)
%MOVE_LIMB Move the foot of one limb by dp = [x y z] in the world frame.
%   q_new = MOVE_LIMB(ROBOT, q, index, dp) solves the inverse kinematics of
%   limb ROBOT(index) (foot position only) and returns the new joint matrix.
%   Meant for limbs not in contact, e.g. to raise a limb after
%   SET_LIMB_CONTACT(ROBOT, index, false).
    limb = ROBOT(index);
    n = limb.n;
    fprintf('Moving limb %s by x = %g | y = %g | z = %g (world frame)\n', ...
        limb_label(limb), dp(1), dp(2), dp(3));
    T_target = transl(dp(1), dp(2), dp(3)) * limb.fkine(q(index, 1:n)).T;
    q_new = q;
    q_new(index, 1:n) = solve_limb_ik(limb, T_target, q(index, 1:n), [1 1 1 0 0 0]);
end
