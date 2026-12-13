function res = analyze_configuration(ROBOT, q, T_base, Q_lim, label)
%ANALYZE_CONFIGURATION Base and limb manipulability ellipsoids of one configuration.
%   res = ANALYZE_CONFIGURATION(ROBOT, q, T_base, Q_lim, label) computes the
%   grasp matrix, the base ellipsoid (ATBVME = res.E_base(1:3,1:3), base
%   frame) and the foot ellipsoids (res.E_limbs, world frame), prints a
%   summary and returns everything in the struct res. Q_lim = [] means no
%   joint velocity scaling.
%
%   res.w_base      translational manipulability of the torso, sqrt(det(ATBVME))
%   res.w_limbs     translational manipulability of each foot
%   res.major_axis  direction of the longest ATBVME axis (world frame)
%   res.major_unique  false when the two longest semi-axes are equal
%   res.minor_axis  direction of the shortest ATBVME axis (world frame)
%   res.axis_ratio  longest / shortest ATBVME semi-axis
    if nargin < 4, Q_lim = []; end
    if nargin < 5, label = ''; end

    contacts = check_contact_limbs(ROBOT);
    r_roots = limb_root_positions(ROBOT, T_base);
    G = compute_grasp_matrix(r_roots, contacts);
    [E_base, Ja] = compute_base_ellipsoid(ROBOT, q, G, T_base, Q_lim);
    E_limbs = limb_ellipsoids(ROBOT, q, Q_lim);

    % principal axes of the ATBVME
    Et = (E_base(1:3,1:3) + E_base(1:3,1:3).') / 2;
    [V, D] = eig(Et);
    [lambda, order] = sort(max(diag(D), 0));
    major = orient_axis(T_base(1:3,1:3) * V(:, order(end)));
    minor = orient_axis(T_base(1:3,1:3) * V(:, order(1)));
    % with two equal longest semi-axes (e.g. a symmetric stance) any direction in
    % their plane is a longest axis, so the plane (normal = minor axis) is reported
    major_unique = lambda(end-1) < (1 - 1e-6) * lambda(end);
    if lambda(1) > 1e-15, ratio = sqrt(lambda(end) / lambda(1)); else, ratio = Inf; end

    N = numel(ROBOT);
    w_limbs = zeros(1, N);
    for i = 1:N
        w_limbs(i) = translational_manipulability(E_limbs(:,:,i));
    end

    res.label = label;
    res.contacts = contacts;
    res.r_roots = r_roots;
    res.G = G;
    res.E_base = E_base;
    res.Ja = Ja;
    res.E_limbs = E_limbs;
    res.w_base = translational_manipulability(E_base);
    res.w_limbs = w_limbs;
    res.major_axis = major;
    res.major_unique = major_unique;
    res.minor_axis = minor;
    res.axis_ratio = ratio;

    fprintf('\n=== %s ===\n', label);
    fprintf('  Base translational manipulability  w_t = %.6g\n', res.w_base);
    if major_unique
        axis_text = ['major axis (world) = ' format_axis(major)];
    else
        axis_text = ['two equal major axes, normal to ' format_axis(minor) ' (world)'];
    end
    fprintf('  ATBVME %s,  axis ratio = %.3g\n', axis_text, ratio);
    states = {'swing', 'contact'};
    for i = 1:N
        fprintf('    limb %-3s [%-7s]  w_t = %.6g\n', limb_label(ROBOT(i)), ...
            states{contacts(i) + 1}, w_limbs(i));
    end
end

function v = orient_axis(v)
% An ellipsoid axis has no sign: make its first clear component (z, then x, then y) positive.
    for k = [3 1 2]
        if abs(v(k)) > 1e-6
            if v(k) < 0, v = -v; end
            return
        end
    end
end

function s = format_axis(v)
    v(abs(v) < 5e-4) = 0;   % no "-0.000"
    s = sprintf('[%.3f %.3f %.3f]', v);
end
