%% GRASSHOPPER: base manipulability of a jumping grasshopper
% ATBVME (Absolute Translational Base Velocity Manipulability Ellipsoid) of
% a grasshopper model, thesis Section 3.3.3, Figs. 3.22-3.28.
%
% Six 3-DOF legs (front, mid, back) with joint velocity limits; the fast
% femur-to-tibia (F2T) joint of the back legs drives the jump. Each stage
% prints the base translational manipulability and the direction of the
% longest ATBVME axis (the preferred jumping direction), and draws:
%   red ellipsoid   = ATBVME (torso)
%   blue ellipsoids = legs in contact,  green = legs not in contact
% Press any key in the Command Window to go to the next stage.
%
% Requires MATLAB R2020a+ (written for R2024a) and Peter Corke's Robotics
% Toolbox for MATLAB (RTB 10.x). The helper functions are in ./functions.

clear; clc; close all;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(fullfile(here, 'functions'));
check_toolbox();

%% Model (Table 3.2 and Fig. 3.20b)
P.W = 0.10;                          % torso width [m]
P.L = 0.50;                          % torso length [m]
P.place = [0.05 0.15 0.25];          % front, mid, back leg roots from the torso front [m]
P.angle = [1/6 2/3 1] * pi;          % leg yaw: gamma_LF, gamma_LM, gamma_LB
P.com_x = 0.15;                      % torso frame (CoM) position along x [m]

alpha = [-pi/2 0 0];
P.front = dh_limb([0 0.08 0.06], alpha, [0 0 0], [], 'front');
P.mid   = dh_limb([0 0.10 0.08], alpha, [0 0 0], [], 'mid');
P.back  = dh_limb([0 0.20 0.18], alpha, [0 0 0], [], 'back');

P.q_front = deg2rad([0 -30 120]);    % eq. (3.27)
P.q_mid   = deg2rad([0 -30 120]);

% Joint velocity limits [B2C C2F F2T] (Section 3.3.3). The fast back F2T
% joint drives the jump. The thesis text gives 4.0 for it, but its figures
% were made with 5.0 (e.g. the ATBVME semi-major axis of Fig. 3.23b, ~0.26 m,
% needs 5.0), so 5.0 is used here. Only the ratios matter for the directions.
qdot_front = [0.8 0.8 0.8];
qdot_mid   = [0.8 0.8 0.8];
qdot_back  = [1.0 1.0 5.0];
Q_lim = diag(repmat([qdot_front qdot_mid qdot_back], 1, 2));   % LF LM LB RF RM RB

% Display options
opts.workspace = [-0.4 0.5 -0.35 0.35 -0.3 0.3];   % axis limits
opts.base_scale = 1;                               % ATBVME semi-axes scale
opts.limb_scale = 0.2;                             % leg ellipsoids semi-axes scale
opts.frame_length = 0.05;
opts.save_dir = '';                                % e.g. 'figures/grasshopper' to save PNGs

figure('Name', 'Grasshopper base manipulability');
ROBOT = [];

%% 1) Jumping configuration (Fig. 3.22)
[ROBOT, q, T_base] = grasshopper(P, ROBOT, [-15 -35 160]);
show_stage(ROBOT, q, T_base, Q_lim, opts, '1) Jumping configuration (Fig. 3.22)');
pause

%% 2) Sensitivity of the jumping configuration: C2F and F2T (Fig. 3.23)
[ROBOT, q, T_base] = grasshopper(P, ROBOT, [-15 -30 160]);
show_stage(ROBOT, q, T_base, Q_lim, opts, '2) C2F = -30 deg, F2T = 160 deg (Fig. 3.23a-b)');
pause

[ROBOT, q, T_base] = grasshopper(P, ROBOT, [-15 -20 170]);
show_stage(ROBOT, q, T_base, Q_lim, opts, '2) C2F = -20 deg, F2T = 170 deg (Fig. 3.23c)');
pause

[ROBOT, q, T_base] = grasshopper(P, ROBOT, [-15 -20 50]);
show_stage(ROBOT, q, T_base, Q_lim, opts, '2) C2F = -20 deg, F2T = 50 deg (Fig. 3.23d)');
pause

%% 2) Sensitivity of the jumping configuration: B2C, wider back legs (Fig. 3.24)
for b2c = [15 25 45 70]
    [ROBOT, q, T_base] = grasshopper(P, ROBOT, [-b2c -40 160]);
    show_stage(ROBOT, q, T_base, Q_lim, opts, ...
        sprintf('2) |B2C| = %g deg, C2F = -40 deg, F2T = 160 deg (Fig. 3.24)', b2c));
    pause
end

%% 2) Asymmetric back legs (Fig. 3.25)
[ROBOT, q, T_base] = grasshopper(P, ROBOT, [-15 -40 120], [15 -40 160]);
show_stage(ROBOT, q, T_base, Q_lim, opts, ...
    '2) Asymmetric back legs, F2T left = 120 deg, right = 160 deg (Fig. 3.25)');
pause

%% 3) One back leg unavailable, i.e. not in contact (Fig. 3.26)
[ROBOT, q, T_base] = grasshopper(P, ROBOT, [-15 -40 160], [], [1 1 0 1 1 1]);
show_stage(ROBOT, q, T_base, Q_lim, opts, '3) Without the left back leg (Fig. 3.26a,c)');
pause

[ROBOT, q, T_base] = grasshopper(P, ROBOT, [-15 -40 160], [], [1 1 1 1 1 0]);
show_stage(ROBOT, q, T_base, Q_lim, opts, '3) Without the right back leg (Fig. 3.26b,d)');
pause

%% 4) Both back legs unavailable (Fig. 3.27)
[ROBOT, q, T_base] = grasshopper(P, ROBOT, [-15 -40 160], [], [1 1 0 1 1 0]);
show_stage(ROBOT, q, T_base, Q_lim, opts, '4) Without both back legs (Fig. 3.27)');
pause

%% 5) CoM moved to the midpoint of the back legs, x = L/2 - 0.25 = 0 (Fig. 3.28)
[ROBOT, q, T_base] = grasshopper(P, ROBOT, [-15 -40 160], [], [], P.L/2 - P.place(3));
show_stage(ROBOT, q, T_base, Q_lim, opts, '5) CoM at the midpoint of the back legs (Fig. 3.28)');


%% Local functions
function [ROBOT, q, T_base] = grasshopper(P, ROBOT_old, back_left_deg, back_right_deg, contact, com_x)
% Grasshopper with the left back leg joints [B2C C2F F2T] in degrees. The
% right back leg mirrors the left one unless back_right_deg is given. Every
% leg root is placed so that its foot touches the ground. contact selects
% the legs in contact (order LF LM LB RF RM RB, default all). ROBOT_old, the
% previous model, is released.
    if nargin < 4 || isempty(back_right_deg), back_right_deg = mirror(back_left_deg); end
    if nargin < 5 || isempty(contact), contact = true(1, 6); end
    if nargin < 6, com_x = P.com_x; end
    release_robot(ROBOT_old);

    q = [P.q_front; P.q_mid; deg2rad(back_left_deg);
         mirror(P.q_front); mirror(P.q_mid); deg2rad(back_right_deg)];
    [root_xy, root_yaw, labels] = layout_hexapod(P.W, P.L, P.place, P.angle);
    limbs = {P.front, P.mid, P.back, P.front, P.mid, P.back};
    ROBOT = build_limbed_robot(limbs, root_xy, root_yaw, q, labels, logical(contact));
    T_base = transl(com_x, 0, ROBOT(1).base.t(3));
end

function q = mirror(q)
% Right-leg joint values mirroring a left leg (opposite B2C angle).
    q(1) = -q(1);
end
