function release_robot(ROBOT)
%RELEASE_ROBOT Delete SerialLink objects that are no longer needed, quietly.
%   The SerialLink destructor of the Robotics Toolbox prints 'in destructor'
%   and deletes the graphics tagged with the robot name. Call this on a
%   robot before replacing it with a new one, to avoid that output.
    for i = 1:numel(ROBOT)
        if isvalid(ROBOT(i))
            evalc('delete(ROBOT(i))');
        end
    end
end
