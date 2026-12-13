"""Torso and limb motions, solved with the toolbox's numerical inverse kinematics."""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np
import roboticstoolbox as rtb
from spatialmath import SE3

from .model import check_contact_limbs, limb_label

_POSITION_ONLY = [1, 1, 1, 0, 0, 0]
_FULL_POSE = [1, 1, 1, 1, 1, 1]


def _solve_ik(limb: rtb.DHRobot, T_target: SE3, q0, mask) -> np.ndarray:
    """Levenberg-Marquardt IK started from ``q0`` only (no random restarts).

    A single search keeps the solution on the same branch as ``q0``, like the
    MATLAB ``ikine``.  ``tol`` bounds 0.5*|e|^2, so 1e-20 means |e| < ~1.4e-10,
    the MATLAB default.  Angles are wrapped to [-pi, pi) as MATLAB does.
    """
    sol = limb.ikine_LM(T_target, q0=np.asarray(q0, dtype=float), mask=mask,
                        ilimit=500, slimit=1, tol=1e-20, joint_limits=False)
    if not sol.success:
        raise RuntimeError(
            f"IK failed for limb {limb_label(limb)} ({sol.reason}): "
            "the requested motion is probably out of reach")
    return (np.asarray(sol.q, dtype=float) + np.pi) % (2 * np.pi) - np.pi


def translate_base(robot: Sequence[rtb.DHRobot], q, T_base: SE3, dp) -> tuple[np.ndarray, SE3]:
    """Translate the torso by ``dp`` (x, y, z in the base frame).

    Every limb root moves with the torso (the limb ``base`` poses are updated
    in place).  Limbs in contact keep their foot fixed on the ground, so their
    joints are recomputed by inverse kinematics; swinging limbs move rigidly
    with the torso.  Returns the new joint matrix and torso pose.
    """
    dp = np.asarray(dp, dtype=float)
    print(f"Translating base by x = {dp[0]:g} | y = {dp[1]:g} | z = {dp[2]:g} (base frame)")
    shift = SE3(T_base.R @ dp)                    # torso displacement in the world frame
    contacts = check_contact_limbs(robot)
    q_new = np.array(q, dtype=float, copy=True)
    for i, limb in enumerate(robot):
        T_foot = limb.fkine(q[i])                 # foot pose before the motion
        limb.base = shift * limb.base
        if contacts[i]:
            mask = _FULL_POSE if limb.n >= 6 else _POSITION_ONLY
            q_new[i] = _solve_ik(limb, T_foot, q[i], mask)
    return q_new, T_base * SE3(dp)


def move_limb(robot: Sequence[rtb.DHRobot], q, index: int, dp) -> np.ndarray:
    """Move the foot of limb ``index`` by ``dp`` (x, y, z in the world frame).

    Meant for limbs that are not in contact (e.g. to raise a limb after
    :func:`~bme.model.set_limb_contact`).  Only the foot position is imposed.
    """
    dp = np.asarray(dp, dtype=float)
    limb = robot[index]
    print(f"Moving limb {limb_label(limb)} by x = {dp[0]:g} | y = {dp[1]:g} | z = {dp[2]:g} (world frame)")
    T_target = SE3(dp) * limb.fkine(q[index])
    q_new = np.array(q, dtype=float, copy=True)
    q_new[index] = _solve_ik(limb, T_target, q[index], _POSITION_ONLY)
    return q_new
