function draw_configuration(ROBOT, q, T_base, res, opts)
%DRAW_CONFIGURATION Draw robot, frames, polygons and ellipsoids in the current axes.
%   DRAW_CONFIGURATION(ROBOT, q, T_base, res, opts) clears the current axes
%   and draws, for the result res of ANALYZE_CONFIGURATION:
%     - the limbs (SerialLink.plot) with their root and foot frames;
%     - the torso frame and the torso polygon (red) through the limb roots;
%     - the support polygon (green) through the feet in contact;
%     - the CoM projection on the ground (orange);
%     - the ATBVME (red) and the foot ellipsoids (blue: contact, green: swing).
%   opts fields: workspace (axis limits), base_scale and limb_scale (factors
%   on the ellipsoid semi-axes, display only), frame_length.
%   The camera view chosen by the user is kept between calls.
    ax = gca;
    first_draw = isempty(get(ax, 'Children'));
    [az, el] = view(ax);
    cla(ax);
    hold(ax, 'on');

    plot_robot(ROBOT, q, opts.workspace);

    N = numel(ROBOT);
    feet = zeros(N, 3);
    roots = zeros(N, 3);
    frame_args = {'rgb', 'length', opts.frame_length, 'arrow', 'width', 0.5, 'thick', 0.6};
    for i = 1:N
        T_foot = ROBOT(i).fkine(q(i, 1:ROBOT(i).n));
        feet(i,:) = T_foot.t.';
        T_root = ROBOT(i).base.T;
        roots(i,:) = T_root(1:3,4).';
        trplot(T_root, frame_args{:});                  % limb root frame
    end
    trplot(T_base, frame_args{:});                      % torso frame

    % torso polygon: limb roots in angular order around their centroid
    c = mean(roots(:,1:2), 1);
    [~, order] = sort(atan2(roots(:,2) - c(2), roots(:,1) - c(1)));
    P = roots([order; order(1)], :);
    plot3(P(:,1), P(:,2), P(:,3), 'Color', 'r', 'LineWidth', 1.5);

    % support polygon: convex hull of the feet in contact
    F = feet(res.contacts, :);
    if size(F, 1) >= 3
        try
            F = F(convhull(F(:,1), F(:,2)), :);         % closed polygon
        catch
            % collinear feet: keep them as a segment
        end
    end
    if size(F, 1) >= 2
        plot3(F(:,1), F(:,2), F(:,3), 'Color', 'g', 'LineWidth', 1.5);
    end

    % CoM (torso origin) projected on the ground
    if any(res.contacts)
        ground_z = mean(feet(res.contacts, 3));
    else
        ground_z = 0;
    end
    plot3(T_base(1,4), T_base(2,4), ground_z, 'o', 'Color', '#FF6E00', ...
        'MarkerSize', 10, 'MarkerFaceColor', '#FF6E00');

    % ATBVME: core expressed in the base frame, rotated into the world frame
    R = T_base(1:3,1:3);
    plot_ellipsoid_lines(R * res.E_base(1:3,1:3) * R.', T_base(1:3,4), 'r', opts.base_scale);
    for i = 1:N
        if res.contacts(i), color = 'b'; else, color = 'g'; end
        plot_ellipsoid_lines(res.E_limbs(1:3,1:3,i), feet(i,:), color, opts.limb_scale);
    end

    axis(ax, opts.workspace);
    daspect(ax, [1 1 1]);
    grid(ax, 'on');
    xlabel(ax, 'x [m]');
    ylabel(ax, 'y [m]');
    zlabel(ax, 'z [m]');
    if first_draw
        view(ax, 3);
    else
        view(ax, az, el);
    end
end
