function label = limb_label(limb)
%LIMB_LABEL Name of a limb without the contact suffix (e.g. 'LF').
    label = char(limb.name);
    suffix = '_{contact}';
    if endsWith(label, suffix)
        label = label(1:end-numel(suffix));
    end
end
