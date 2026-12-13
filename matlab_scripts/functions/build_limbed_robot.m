function ROBOT = build_limbed_robot(limbs, root_xy, root_yaw, q_ref, labels, contact_mask, T_tool)
%BUILD_LIMBED_ROBOT Assemble a multi-limbed robot from one limb model per limb.
%   ROBOT = BUILD_LIMBED_ROBOT(limbs, root_xy, root_yaw, q_ref, labels, contact_mask)
%   returns a 1xN array of SerialLink objects, one per limb. limbs is a 1xN
%   cell array with the limb model (SerialLink) of each limb; its copy is
%   placed with the root at root_xy(i,:), yaw root_yaw(i), and at the height
%   that puts the foot on the ground (z = 0) when the limb is in the
%   configuration q_ref(i,:). Limb i is named labels{i}, plus '_{contact}'
%   if contact_mask(i) is true (see CHECK_CONTACT_LIMBS).
%
%   ROBOT = BUILD_LIMBED_ROBOT(..., T_tool) sets the foot (tool) transform;
%   the default is the pure rotation trotx(pi/2)*troty(pi/2)*trotz(pi/2).
%
%   The torso is not part of ROBOT: keep its pose T_base (4x4) separately.
    if nargin < 7 || isempty(T_tool)
        T_tool = trotx(pi/2) * troty(pi/2) * trotz(pi/2);
    end
    for i = 1:numel(limbs)
        T_root = transl(root_xy(i,1), root_xy(i,2), 0) * trotz(root_yaw(i));
        name = labels{i};
        if contact_mask(i)
            name = [name '_{contact}'];
        end
        limb = SerialLink(limbs{i}, 'name', name, 'base', T_root, 'tool', T_tool);
        foot = limb.fkine(q_ref(i, 1:limb.n));
        limb.base = transl(0, 0, -foot.t(3)) * T_root;   % foot on the ground
        if i == 1
            ROBOT = limb;
        else
            ROBOT(i) = limb;
        end
    end
end
