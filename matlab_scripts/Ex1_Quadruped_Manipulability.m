%% EX1: LimbedEx1, quadruped with 3-DOF limbs
% Base manipulability of a 4-limbed robot, thesis Section 3.3.2,
% Figs. 3.11-3.14. Starting from the walking configuration, the torso is
% translated and one limb is raised. Each stage prints the base
% translational manipulability and draws:
%   red ellipsoid   = ATBVME (torso)
%   blue ellipsoids = limbs in contact,  green = limbs not in contact
% Press any key in the Command Window to go to the next stage.
%
% Requires MATLAB R2020a+ (written for R2024a) and Peter Corke's Robotics
% Toolbox for MATLAB (RTB 10.x). The helper functions are in ./functions.

clear; clc; close all;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(fullfile(here, 'functions'));
check_toolbox();

%% Model (Table 3.1): anthropomorphic 3-DOF limb (coxa, femur, tibia)
P.W = 0.45;                                   % torso width [m]
P.L = 0.45;                                   % torso length [m]
P.limb = dh_limb([0 0.35 0.35], [-pi/2 0 0], [0.1 0 0]);
P.q_walk = [0, -pi/6, 2*pi/3];                % walking configuration q_W
LF = 1;                                       % limb order: LF, LH, RH, RF

% Joint velocity limits [B2C C2F F2T]. Set use_velocity_limits = true to
% scale the ellipsoids by them (Section 3.3.4); false = unit joint sphere,
% as in the thesis figures.
use_velocity_limits = false;
qdot_max = [0.8 1.8 2.5];
if use_velocity_limits
    Q_lim = diag(repmat(qdot_max, 1, 4));
else
    Q_lim = [];
end

% Display options
opts.workspace = [-0.8 0.8 -0.8 0.8 -0.3 0.9];    % axis limits
opts.base_scale = 1;                              % ATBVME semi-axes scale
opts.limb_scale = 0.25;                           % foot ellipsoids semi-axes scale
opts.frame_length = 0.08;
opts.save_dir = '';                               % e.g. 'figures/ex1' to save PNGs

figure('Name', 'LimbedEx1 - quadruped base manipulability');
ROBOT = [];

%% Walking configuration (Fig. 3.11)
[ROBOT, q, T_base] = walking_configuration(P, ROBOT);
show_stage(ROBOT, q, T_base, Q_lim, opts, 'Walking configuration (Fig. 3.11)');
pause

%% Base z translations (Fig. 3.12)
for z = [0.2 0.4]
    [ROBOT, q, T_base] = walking_configuration(P, ROBOT);
    [q, T_base] = translate_base(ROBOT, q, T_base, [0 0 z]);
    show_stage(ROBOT, q, T_base, Q_lim, opts, sprintf('Base z = %g (Fig. 3.12)', z));
    pause
end

%% Base x, y, z translations (Fig. 3.13)
for xy = [0.15 0; -0.1 -0.3].'
    [ROBOT, q, T_base] = walking_configuration(P, ROBOT);
    [q, T_base] = translate_base(ROBOT, q, T_base, [0 0 0.1]);
    [q, T_base] = translate_base(ROBOT, q, T_base, [xy(1) xy(2) 0]);
    show_stage(ROBOT, q, T_base, Q_lim, opts, ...
        sprintf('Base z = 0.1, x = %g, y = %g (Fig. 3.13)', xy(1), xy(2)));
    pause
end

%% Raise LF, then translate the torso on the other three limbs (Fig. 3.14)
[ROBOT, q, T_base] = walking_configuration(P, ROBOT);
[q, T_base] = translate_base(ROBOT, q, T_base, [0 0 0.1]);
set_limb_contact(ROBOT, LF, false);
q = move_limb(ROBOT, q, LF, [0 0 0.15]);
show_stage(ROBOT, q, T_base, Q_lim, opts, 'Base z = 0.1, LF raised (Fig. 3.14a-b)');
pause

[q, T_base] = translate_base(ROBOT, q, T_base, [-0.1 -0.1 0]);
show_stage(ROBOT, q, T_base, Q_lim, opts, ...
    'Base z = 0.1, x = -0.1, y = -0.1, LF raised (Fig. 3.14c-d)');


%% Local functions
function [ROBOT, q, T_base] = walking_configuration(P, ROBOT_old)
% All four feet on the ground, limbs in q_W, torso frame at the limb-root
% height. ROBOT_old, the previous model, is released.
    release_robot(ROBOT_old);
    [root_xy, root_yaw, labels] = layout_quadruped(P.W, P.L);
    q = repmat(P.q_walk, 4, 1);
    ROBOT = build_limbed_robot(repmat({P.limb}, 1, 4), root_xy, root_yaw, q, labels, true(1, 4));
    T_base = transl(0, 0, ROBOT(1).base.t(3));
end
