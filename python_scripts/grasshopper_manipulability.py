#!/usr/bin/env python3
"""Grasshopper: ATBVME of a jumping grasshopper (thesis Section 3.3.3, Figs. 3.22-3.28).

Six 3-DOF legs (front, mid, back) with joint velocity limits; the fast
femur-to-tibia joint of the back legs drives the jump.  Each stage prints the
base translational manipulability and the direction of the longest ATBVME
axis (the preferred jumping direction).

    python grasshopper_manipulability.py                      # one window per stage
    python grasshopper_manipulability.py --save-dir figures/grasshopper --no-show
"""

import numpy as np
from spatialmath import SE3

from bme import build_limbed_robot, dh_limb, layout_hexapod
from bme.runner import ExampleRunner, example_parser

# ----------------------------------------------------------------------------
# Model (Table 3.2 and Fig. 3.20b)
# ----------------------------------------------------------------------------
W, L = 0.10, 0.50                       # torso width and length [m]
PLACE = [0.05, 0.15, 0.25]              # front, mid, back leg roots from the torso front [m]
ANGLE = np.array([1 / 6, 2 / 3, 1.0]) * np.pi   # leg yaw: gamma_LF, gamma_LM, gamma_LB
COM_X = 0.15                            # torso frame (CoM) position along x [m]

ALPHA = [-np.pi / 2, 0.0, 0.0]
ZERO = [0.0, 0.0, 0.0]
FRONT = dh_limb(a=[0.0, 0.08, 0.06], alpha=ALPHA, d=ZERO, name="front")
MID = dh_limb(a=[0.0, 0.10, 0.08], alpha=ALPHA, d=ZERO, name="mid")
BACK = dh_limb(a=[0.0, 0.20, 0.18], alpha=ALPHA, d=ZERO, name="back")

Q_FRONT = np.deg2rad([0.0, -30.0, 120.0])       # eq. 3.27
Q_MID = np.deg2rad([0.0, -30.0, 120.0])

# Joint velocity limits [B2C, C2F, F2T] (Section 3.3.3).  The fast back F2T joint
# drives the jump.  The thesis text gives 4.0 for it, but its figures were made with
# 5.0 (e.g. the ATBVME semi-major axis of Fig. 3.23b, ~0.26 m, needs 5.0), so 5.0 is
# used here.  Only the ratios between limits matter for the ellipsoid directions.
QDOT_FRONT = [0.8, 0.8, 0.8]
QDOT_MID = [0.8, 0.8, 0.8]
QDOT_BACK = [1.0, 1.0, 5.0]
QDOT_MAX = np.concatenate([QDOT_FRONT, QDOT_MID, QDOT_BACK] * 2)  # LF LM LB RF RM RB
Q_LIM = np.diag(QDOT_MAX)

# Display only: plot axis limits [x, y, z] and the factor applied to the semi-axes
# of the ellipsoids (the foot ellipsoids are shrunk so they do not hide the robot).
WORKSPACE = [-0.4, 0.5, -0.35, 0.35, -0.3, 0.3]
BASE_SCALE = 1.0
LIMB_SCALE = 0.2


def mirror(q):
    """Right-leg joint values mirroring a left leg (opposite B2C angle)."""
    return np.array([-q[0], q[1], q[2]])


def grasshopper(back_left_deg, back_right_deg=None, contact=(1, 1, 1, 1, 1, 1), com_x=COM_X):
    """Grasshopper with the given back-leg joints [B2C, C2F, F2T] in degrees.

    The right back leg mirrors the left one unless given.  Every leg root is
    placed so that its foot touches the ground.  ``contact`` selects the legs
    in contact (order LF, LM, LB, RF, RM, RB).
    """
    q_lb = np.deg2rad(back_left_deg)
    q_rb = mirror(q_lb) if back_right_deg is None else np.deg2rad(back_right_deg)
    q = np.vstack([Q_FRONT, Q_MID, q_lb, mirror(Q_FRONT), mirror(Q_MID), q_rb])
    root_xy, root_yaw, labels = layout_hexapod(W, L, PLACE, ANGLE)
    robot = build_limbed_robot([FRONT, MID, BACK] * 2, root_xy, root_yaw, q, labels,
                               np.asarray(contact, dtype=bool))
    T_base = SE3(com_x, 0.0, robot[0].base.t[2])
    return robot, q, T_base


def main():
    args = example_parser(__doc__).parse_args()
    run = ExampleRunner(args, WORKSPACE, base_scale=BASE_SCALE, limb_scale=LIMB_SCALE,
                        frame_length=0.05)

    # 1) Jumping configuration
    run.stage("1) Jumping configuration (Fig. 3.22)",
              *grasshopper([-15, -35, 160]), Q_LIM)

    # 2) Sensitivity of the jumping configuration
    run.stage("2) C2F = -30 deg, F2T = 160 deg (Fig. 3.23a-b)",
              *grasshopper([-15, -30, 160]), Q_LIM)
    run.stage("2) C2F = -20 deg, F2T = 170 deg (Fig. 3.23c)",
              *grasshopper([-15, -20, 170]), Q_LIM)
    run.stage("2) C2F = -20 deg, F2T = 50 deg (Fig. 3.23d)",
              *grasshopper([-15, -20, 50]), Q_LIM)
    for b2c in (15, 25, 45, 70):
        run.stage(f"2) |B2C| = {b2c} deg, C2F = -40 deg, F2T = 160 deg (Fig. 3.24)",
                  *grasshopper([-b2c, -40, 160]), Q_LIM)
    run.stage("2) Asymmetric back legs, F2T left = 120 deg, right = 160 deg (Fig. 3.25)",
              *grasshopper([-15, -40, 120], [15, -40, 160]), Q_LIM)

    # 3) One back leg unavailable (not in contact)
    run.stage("3) Without the left back leg (Fig. 3.26a,c)",
              *grasshopper([-15, -40, 160], contact=(1, 1, 0, 1, 1, 1)), Q_LIM)
    run.stage("3) Without the right back leg (Fig. 3.26b,d)",
              *grasshopper([-15, -40, 160], contact=(1, 1, 1, 1, 1, 0)), Q_LIM)

    # 4) Both back legs unavailable
    run.stage("4) Without both back legs (Fig. 3.27)",
              *grasshopper([-15, -40, 160], contact=(1, 1, 0, 1, 1, 0)), Q_LIM)

    # 5) CoM moved to the midpoint of the back legs (x = L/2 - 0.25 = 0)
    run.stage("5) CoM at the midpoint of the back legs (Fig. 3.28)",
              *grasshopper([-15, -40, 160], com_x=L / 2 - PLACE[2]), Q_LIM)


if __name__ == "__main__":
    main()
