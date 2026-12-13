function contacts = check_contact_limbs(ROBOT)
%CHECK_CONTACT_LIMBS Logical 1xN mask, true for each limb in contact with the ground.
%   A limb is in contact when its name ends with '_{contact}' (see
%   SET_LIMB_CONTACT).
    contacts = false(1, numel(ROBOT));
    for i = 1:numel(ROBOT)
        contacts(i) = endsWith(char(ROBOT(i).name), '_{contact}');
    end
end
