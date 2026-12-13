function ROBOT = set_limb_contact(ROBOT, index, in_contact)
%SET_LIMB_CONTACT Put a limb in contact with the ground, or lift it.
%   SET_LIMB_CONTACT(ROBOT, index, true) marks limb ROBOT(index) as in
%   contact (name '<label>_{contact}'); with false it marks it as swinging
%   (name '<label>'). SerialLink is a handle class, so ROBOT is changed in
%   place; it is also returned for convenience.
    name = limb_label(ROBOT(index));
    if in_contact
        name = [name '_{contact}'];
    end
    ROBOT(index).name = name;
end
