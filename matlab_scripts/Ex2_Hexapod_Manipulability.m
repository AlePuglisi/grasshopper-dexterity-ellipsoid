%% EX2: LimbedEx2, hexapod with 3-DOF limbs
% Base manipulability of a 6-limbed robot with the LimbedEx1 limb, thesis
% Section 3.3.2, Figs. 3.16-3.19. Starting from the walking configuration,
% the torso is translated and some limbs are raised. Each stage prints the
% base translational manipulability and draws:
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

%% Model: LimbedEx1 limb (Table 3.1), three limbs on each side of the torso
P.W = 0.45;                                   % torso width [m]
P.L = 0.45;                                   % torso length [m]
P.place = [0.05 0.225 0.40];                  % limb roots from the torso front [m]
P.angle = [1/6 1/2 2/3] * pi;                 % yaw of the left limbs (right: mirrored)
P.limb = dh_limb([0 0.35 0.35], [-pi/2 0 0], [0.1 0 0]);
P.q_walk = [0, -pi/6, 2*pi/3];                % walking configuration q_W
LF = 1; LM = 2; LB = 3; RF = 4; RM = 5; RB = 6; %#ok<NASGU>

% Joint velocity limits [B2C C2F F2T]. Set use_velocity_limits = true to
% scale the ellipsoids by them (Section 3.3.4); false = unit joint sphere,
% as in the thesis figures.
use_velocity_limits = false;
qdot_max = [1.5 2.0 3.0];
if use_velocity_limits
    Q_lim = diag(repmat(qdot_max, 1, 6));
else
    Q_lim = [];
end

% Display options
opts.workspace = [-0.9 0.9 -0.9 0.9 -0.3 0.9];    % axis limits
opts.base_scale = 1;                              % ATBVME semi-axes scale
opts.limb_scale = 0.25;                           % foot ellipsoids semi-axes scale
opts.frame_length = 0.08;
opts.save_dir = '';                               % e.g. 'figures/ex2' to save PNGs

figure('Name', 'LimbedEx2 - hexapod base manipulability');
ROBOT = [];

%% Walking configuration (Fig. 3.16)
[ROBOT, q, T_base] = walking_configuration(P, ROBOT);
show_stage(ROBOT, q, T_base, Q_lim, opts, 'Walking configuration (Fig. 3.16)');
pause

%% Base z translations (Fig. 3.17)
for z = [0.2 0.4]
    [ROBOT, q, T_base] = walking_configuration(P, ROBOT);
    [q, T_base] = translate_base(ROBOT, q, T_base, [0 0 z]);
    show_stage(ROBOT, q, T_base, Q_lim, opts, sprintf('Base z = %g (Fig. 3.17)', z));
    pause
end

%% Base x, y, z translation (Fig. 3.18)
[ROBOT, q, T_base] = walking_configuration(P, ROBOT);
[q, T_base] = translate_base(ROBOT, q, T_base, [-0.2 0.1 0.15]);
show_stage(ROBOT, q, T_base, Q_lim, opts, 'Base x = -0.2, y = 0.1, z = 0.15 (Fig. 3.18)');
pause

%% Front limbs raised, then torso moved backwards (Fig. 3.19a-d)
[ROBOT, q, T_base] = walking_configuration(P, ROBOT);
[q, T_base] = translate_base(ROBOT, q, T_base, [0 0 0.15]);
q = raise_limbs(ROBOT, q, [LF RF], 0.15);
show_stage(ROBOT, q, T_base, Q_lim, opts, 'LF and RF raised, z = 0.15 (Fig. 3.19a-b)');
pause

[q, T_base] = translate_base(ROBOT, q, T_base, [-0.2 0 0]);
show_stage(ROBOT, q, T_base, Q_lim, opts, 'LF and RF raised, z = 0.15, x = -0.2 (Fig. 3.19c-d)');
pause

%% Tripod: LF, LB and RM raised (Fig. 3.19e-f)
[ROBOT, q, T_base] = walking_configuration(P, ROBOT);
[q, T_base] = translate_base(ROBOT, q, T_base, [0 0 0.15]);
q = raise_limbs(ROBOT, q, [LF LB RM], 0.15);
show_stage(ROBOT, q, T_base, Q_lim, opts, 'LF, LB and RM raised, z = 0.15 (Fig. 3.19e-f)');


%% Local functions
function [ROBOT, q, T_base] = walking_configuration(P, ROBOT_old)
% All six feet on the ground, limbs in q_W, torso frame at the limb-root
% height. ROBOT_old, the previous model, is released.
    release_robot(ROBOT_old);
    [root_xy, root_yaw, labels] = layout_hexapod(P.W, P.L, P.place, P.angle);
    q = repmat(P.q_walk, 6, 1);
    ROBOT = build_limbed_robot(repmat({P.limb}, 1, 6), root_xy, root_yaw, q, labels, true(1, 6));
    T_base = transl(0, 0, ROBOT(1).base.t(3));
end

function q = raise_limbs(ROBOT, q, limbs, height)
% Lift the given limbs off the ground by height metres.
    for i = limbs
        set_limb_contact(ROBOT, i, false);
        q = move_limb(ROBOT, q, i, [0 0 height]);
    end
end
