function check_toolbox()
%CHECK_TOOLBOX Stop with a clear message if the Robotics Toolbox is not usable.
%   Checks that Peter Corke's Robotics Toolbox for MATLAB (RTB 10.x) is on
%   the path, and that its rotx/roty/rotz (radians) are not shadowed by the
%   functions with the same names of other toolboxes (e.g. Phased Array
%   System Toolbox, in degrees), which would silently corrupt every pose.
    if exist('SerialLink', 'class') ~= 8 || exist('Link', 'class') ~= 8
        error('bme:toolbox', ['Peter Corke''s Robotics Toolbox for MATLAB (RTB 10.x) ' ...
            'is not on the MATLAB path. Install it (Add-On Explorer, or ' ...
            'https://petercorke.com/toolboxes/robotics-toolbox/) and run startup_rvc.']);
    end
    T = trotz(pi/2);
    if abs(T(1,1)) > 1e-9
        error('bme:toolbox', ['trotz does not work in radians: another toolbox shadows ' ...
            'the Robotics Toolbox rotx/roty/rotz. Move the Robotics Toolbox to the top ' ...
            'of the MATLAB path (check with: which rotz -all).']);
    end
end
