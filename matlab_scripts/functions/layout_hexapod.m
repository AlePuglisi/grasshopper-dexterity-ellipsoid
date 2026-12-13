function [root_xy, root_yaw, labels] = layout_hexapod(W, L, place, angle)
%LAYOUT_HEXAPOD Three limbs on each side of a W x L torso (LimbedEx2, grasshopper).
%   [root_xy, root_yaw, labels] = LAYOUT_HEXAPOD(W, L, place, angle):
%   place(k) is the distance of the k-th left limb root from the front of the
%   torso and angle(k) its yaw; the right side mirrors the left one. Limbs
%   are ordered LF, LM, LB, RF, RM, RB.
    assert(numel(place) == 3 && numel(angle) == 3, 'place and angle need 3 values');
    x = L/2 - place(:);
    root_xy = [x, repmat(W/2, 3, 1);
               x, repmat(-W/2, 3, 1)];
    root_yaw = [angle(:); -angle(:)].';
    labels = {'LF', 'LM', 'LB', 'RF', 'RM', 'RB'};
end
