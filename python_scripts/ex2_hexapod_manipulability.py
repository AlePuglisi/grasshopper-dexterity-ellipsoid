#!/usr/bin/env python3
"""LimbedEx2: hexapod with 3-DOF limbs (thesis Section 3.3.2, Figs. 3.16-3.19).

Same limb as LimbedEx1, three limbs per side.  Starting from the walking
configuration, the torso is translated and some limbs are raised; each stage
prints the base translational manipulability and draws the ellipsoids.

    python ex2_hexapod_manipulability.py                      # one window per stage
    python ex2_hexapod_manipulability.py --save-dir figures/ex2 --no-show
    python ex2_hexapod_manipulability.py --velocity-limits    # scale by joint limits
"""

import numpy as np
from spatialmath import SE3

from bme import (build_limbed_robot, dh_limb, layout_hexapod, move_limb, set_limb_contact,
                 translate_base)
from bme.runner import ExampleRunner, example_parser

# ----------------------------------------------------------------------------
# Model: LimbedEx1 limb (Table 3.1), three limbs on each side of the torso
# ----------------------------------------------------------------------------
W, L = 0.45, 0.45                                   # torso width and length [m]
PLACE = [0.05, 0.225, 0.40]                         # limb roots from the torso front [m]
ANGLE = np.array([1 / 6, 1 / 2, 2 / 3]) * np.pi     # yaw of the left limbs (right: mirrored)
LIMB = dh_limb(a=[0.0, 0.35, 0.35], alpha=[-np.pi / 2, 0.0, 0.0], d=[0.1, 0.0, 0.0])
Q_WALK = np.array([0.0, -np.pi / 6, 2 * np.pi / 3])  # walking configuration q_W
N_LIMB = 6
LF, LM, LB, RF, RM, RB = range(N_LIMB)

# Optional joint velocity limits [B2C, C2F, F2T] (--velocity-limits, Section 3.3.4).
QDOT_MAX = [1.5, 2.0, 3.0]

# Display only: plot axis limits [x, y, z] and ellipsoid semi-axis scale factors.
WORKSPACE = [-0.9, 0.9, -0.9, 0.9, -0.3, 0.9]
BASE_SCALE = 1.0
LIMB_SCALE = 0.25


def walking_configuration():
    """All six feet on the ground, limbs in q_W, torso frame at the limb-root height."""
    root_xy, root_yaw, labels = layout_hexapod(W, L, PLACE, ANGLE)
    q = np.tile(Q_WALK, (N_LIMB, 1))
    robot = build_limbed_robot([LIMB] * N_LIMB, root_xy, root_yaw, q, labels, [True] * N_LIMB)
    T_base = SE3(0.0, 0.0, robot[0].base.t[2])
    return robot, q, T_base


def raise_limbs(robot, q, limbs, height=0.15):
    """Lift the given limbs off the ground by ``height`` metres."""
    for i in limbs:
        set_limb_contact(robot, i, False)
        q = move_limb(robot, q, i, [0.0, 0.0, height])
    return q


def main():
    parser = example_parser(__doc__)
    parser.add_argument("--velocity-limits", action="store_true",
                        help=f"scale by joint velocity limits {QDOT_MAX} (default: unit sphere)")
    args = parser.parse_args()
    Q_lim = np.diag(np.tile(QDOT_MAX, N_LIMB)) if args.velocity_limits else None
    run = ExampleRunner(args, WORKSPACE, base_scale=BASE_SCALE, limb_scale=LIMB_SCALE)

    robot, q, T_base = walking_configuration()
    run.stage("Walking configuration (Fig. 3.16)", robot, q, T_base, Q_lim)

    # Base z translations (Fig. 3.17)
    for z in (0.2, 0.4):
        robot, q, T_base = walking_configuration()
        q, T_base = translate_base(robot, q, T_base, [0.0, 0.0, z])
        run.stage(f"Base z = {z} (Fig. 3.17)", robot, q, T_base, Q_lim)

    # Base x, y, z translation (Fig. 3.18)
    robot, q, T_base = walking_configuration()
    q, T_base = translate_base(robot, q, T_base, [-0.2, 0.1, 0.15])
    run.stage("Base x = -0.2, y = 0.1, z = 0.15 (Fig. 3.18)", robot, q, T_base, Q_lim)

    # Front limbs raised, then torso moved backwards (Fig. 3.19a-d)
    robot, q, T_base = walking_configuration()
    q, T_base = translate_base(robot, q, T_base, [0.0, 0.0, 0.15])
    q = raise_limbs(robot, q, [LF, RF])
    run.stage("LF and RF raised, z = 0.15 (Fig. 3.19a-b)", robot, q, T_base, Q_lim)
    q, T_base = translate_base(robot, q, T_base, [-0.2, 0.0, 0.0])
    run.stage("LF and RF raised, z = 0.15, x = -0.2 (Fig. 3.19c-d)", robot, q, T_base, Q_lim)

    # Tripod: LF, LB and RM raised (Fig. 3.19e-f)
    robot, q, T_base = walking_configuration()
    q, T_base = translate_base(robot, q, T_base, [0.0, 0.0, 0.15])
    q = raise_limbs(robot, q, [LF, LB, RM])
    run.stage("LF, LB and RM raised, z = 0.15 (Fig. 3.19e-f)", robot, q, T_base, Q_lim)


if __name__ == "__main__":
    main()
