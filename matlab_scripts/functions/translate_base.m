function [q_new, T_base_new] = translate_base(ROBOT, q, T_base, dp)
%TRANSLATE_BASE Translate the torso, keeping the feet in contact fixed on the ground.
%   [q_new, T_base_new] = TRANSLATE_BASE(ROBOT, q, T_base, dp) translates the
%   torso by dp = [x y z] (base frame). Every limb root moves with the torso
%   (ROBOT(i).base is updated in place, SerialLink being a handle class).
%   Limbs in contact keep their foot where it is, so their joints are
%   recomputed by inverse kinematics; swinging limbs move rigidly with the
%   torso. Returns the new N x n joint matrix and the new 4x4 torso pose.
    fprintf('Translating base by x = %g | y = %g | z = %g (base frame)\n', dp(1), dp(2), dp(3));
    t_world = T_base(1:3,1:3) * dp(:);              % torso displacement, world frame
    shift = transl(t_world(1), t_world(2), t_world(3));
    contacts = check_contact_limbs(ROBOT);
    q_new = q;
    for i = 1:numel(ROBOT)
        n = ROBOT(i).n;
        T_foot = ROBOT(i).fkine(q(i, 1:n));         % foot pose before the motion
        ROBOT(i).base = shift * ROBOT(i).base.T;
        if contacts(i)
            if n >= 6
                mask = [1 1 1 1 1 1];
            else
                mask = [1 1 1 0 0 0];               % position only
            end
            q_new(i, 1:n) = solve_limb_ik(ROBOT(i), T_foot.T, q(i, 1:n), mask);
        end
    end
    T_base_new = T_base * transl(dp(1), dp(2), dp(3));
end
