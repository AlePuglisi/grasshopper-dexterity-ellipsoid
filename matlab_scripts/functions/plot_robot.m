function plot_robot(ROBOT, q, workspace)
%PLOT_ROBOT Draw all the limbs with the Robotics Toolbox SerialLink.plot.
%   PLOT_ROBOT(ROBOT, q, workspace) draws limb i in the configuration q(i,:)
%   in the current axes; workspace = [xmin xmax ymin ymax zmin zmax] sets the
%   size of the drawn links.
    for i = 1:numel(ROBOT)
        ROBOT(i).plot(q(i, 1:ROBOT(i).n), 'workspace', workspace, ...
            'noshadow', 'nobase', 'notiles', 'noname', 'scale', 0.6);
    end
end
