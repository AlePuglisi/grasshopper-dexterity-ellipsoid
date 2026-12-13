function h = plot_ellipsoid_lines(E, center, color, scale)
%PLOT_ELLIPSOID_LINES Wireframe of the ellipsoid x'*inv(E)*x = 1 centred in center.
%   h = PLOT_ELLIPSOID_LINES(E, center, color) draws the 3x3 ellipsoid core E
%   (e.g. E_base(1:3,1:3)): its semi-axes are sqrt(eig(E)). A singular E
%   gives a flat ellipsoid.
%   PLOT_ELLIPSOID_LINES(E, center, color, scale) multiplies the semi-axes
%   by scale (display only).
    if nargin < 4 || isempty(scale), scale = 1; end
    E = (E + E.') / 2;
    [V, D] = eig(E);
    radii = scale * sqrt(max(diag(D), 0));
    [X, Y, Z] = sphere(30);
    P = V * diag(radii) * [X(:).'; Y(:).'; Z(:).'];
    X = reshape(P(1,:), size(X)) + center(1);
    Y = reshape(P(2,:), size(Y)) + center(2);
    Z = reshape(P(3,:), size(Z)) + center(3);
    h = surf(X, Y, Z, 'FaceColor', 'none', 'EdgeColor', color, 'LineWidth', 0.3);
end
