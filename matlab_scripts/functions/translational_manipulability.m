function w = translational_manipulability(E)
%TRANSLATIONAL_MANIPULABILITY Yoshikawa index of the translational part, sqrt(det(E(1:3,1:3))).
    w = sqrt(max(det(E(1:3,1:3)), 0));
end
