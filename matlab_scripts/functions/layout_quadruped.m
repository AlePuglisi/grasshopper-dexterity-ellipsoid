function [root_xy, root_yaw, labels] = layout_quadruped(W, L)
%LAYOUT_QUADRUPED Limb roots at the corners of a W x L torso (LimbedEx1).
%   [root_xy, root_yaw, labels] = LAYOUT_QUADRUPED(W, L) returns the xy
%   position (4x2) and yaw (1x4) of each limb root, with limbs ordered
%   LF, LH, RH, RF and pointing outwards along the torso diagonals.
    root_xy = [ L/2  W/2;
               -L/2  W/2;
               -L/2 -W/2;
                L/2 -W/2];
    root_yaw = [pi/4, 3*pi/4, -3*pi/4, -pi/4];
    labels = {'LF', 'LH', 'RH', 'RF'};
end
