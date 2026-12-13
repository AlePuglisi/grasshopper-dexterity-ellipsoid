#!/usr/bin/env python3
"""LimbedEx1: quadruped with 3-DOF limbs (thesis Section 3.3.2, Figs. 3.11-3.14).

Starting from the walking configuration, the torso is translated and one
limb is raised; each stage prints the base translational manipulability and
draws the ATBVME (red) and the foot ellipsoids (blue: contact, green: swing).

    python ex1_quadruped_manipulability.py                    # one window per stage
    python ex1_quadruped_manipulability.py --save-dir figures/ex1 --no-show
    python ex1_quadruped_manipulability.py --velocity-limits  # scale by joint limits
"""

import numpy as np
from spatialmath import SE3

from bme import (build_limbed_robot, dh_limb, layout_quadruped, move_limb, set_limb_contact,
                 translate_base)
from bme.runner import ExampleRunner, example_parser

# ----------------------------------------------------------------------------
# Model (Table 3.1): anthropomorphic 3-DOF limb (coxa, femur, tibia)
# ----------------------------------------------------------------------------
W, L = 0.45, 0.45                                   # torso width and length [m]
LIMB = dh_limb(a=[0.0, 0.35, 0.35], alpha=[-np.pi / 2, 0.0, 0.0], d=[0.1, 0.0, 0.0])
Q_WALK = np.array([0.0, -np.pi / 6, 2 * np.pi / 3])  # walking configuration q_W
N_LIMB = 4
LF = 0                                              # limb order: LF, LH, RH, RF

# Optional joint velocity limits [B2C, C2F, F2T] (--velocity-limits, Section 3.3.4).
QDOT_MAX = [0.8, 1.8, 2.5]

# Display only: plot axis limits [x, y, z] and ellipsoid semi-axis scale factors.
WORKSPACE = [-0.8, 0.8, -0.8, 0.8, -0.3, 0.9]
BASE_SCALE = 1.0
LIMB_SCALE = 0.25


def walking_configuration():
    """All four feet on the ground, limbs in q_W, torso frame at the limb-root height."""
    root_xy, root_yaw, labels = layout_quadruped(W, L)
    q = np.tile(Q_WALK, (N_LIMB, 1))
    robot = build_limbed_robot([LIMB] * N_LIMB, root_xy, root_yaw, q, labels, [True] * N_LIMB)
    T_base = SE3(0.0, 0.0, robot[0].base.t[2])
    return robot, q, T_base


def main():
    parser = example_parser(__doc__)
    parser.add_argument("--velocity-limits", action="store_true",
                        help=f"scale by joint velocity limits {QDOT_MAX} (default: unit sphere)")
    args = parser.parse_args()
    Q_lim = np.diag(np.tile(QDOT_MAX, N_LIMB)) if args.velocity_limits else None
    run = ExampleRunner(args, WORKSPACE, base_scale=BASE_SCALE, limb_scale=LIMB_SCALE)

    robot, q, T_base = walking_configuration()
    run.stage("Walking configuration (Fig. 3.11)", robot, q, T_base, Q_lim)

    # Base z translations (Fig. 3.12)
    for z in (0.2, 0.4):
        robot, q, T_base = walking_configuration()
        q, T_base = translate_base(robot, q, T_base, [0.0, 0.0, z])
        run.stage(f"Base z = {z} (Fig. 3.12)", robot, q, T_base, Q_lim)

    # Base x, y, z translations (Fig. 3.13)
    for x, y in ((0.15, 0.0), (-0.1, -0.3)):
        robot, q, T_base = walking_configuration()
        q, T_base = translate_base(robot, q, T_base, [0.0, 0.0, 0.1])
        q, T_base = translate_base(robot, q, T_base, [x, y, 0.0])
        run.stage(f"Base z = 0.1, x = {x:g}, y = {y:g} (Fig. 3.13)", robot, q, T_base, Q_lim)

    # Raise LF, then translate the torso on the other three limbs (Fig. 3.14)
    robot, q, T_base = walking_configuration()
    q, T_base = translate_base(robot, q, T_base, [0.0, 0.0, 0.1])
    set_limb_contact(robot, LF, False)
    q = move_limb(robot, q, LF, [0.0, 0.0, 0.15])
    run.stage("Base z = 0.1, LF raised (Fig. 3.14a-b)", robot, q, T_base, Q_lim)

    q, T_base = translate_base(robot, q, T_base, [-0.1, -0.1, 0.0])
    run.stage("Base z = 0.1, x = -0.1, y = -0.1, LF raised (Fig. 3.14c-d)",
              robot, q, T_base, Q_lim)


if __name__ == "__main__":
    main()
