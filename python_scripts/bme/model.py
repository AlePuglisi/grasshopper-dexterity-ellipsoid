"""Kinematic model of a multi-limbed robot, built on Peter Corke's Robotics Toolbox.

A multi-limbed robot is a plain ``list`` of :class:`roboticstoolbox.DHRobot`
objects, one per limb.  The ``base`` of each limb is the pose of its *root*
(where the limb is attached to the torso) in the world frame, and its ``tool``
is the foot frame.  The torso has no object of its own: its pose ``T_base``
(an :class:`spatialmath.SE3`) is kept by the caller and passed around.

Whether a limb touches the ground is stored in its name, exactly as in the
MATLAB implementation: a limb in contact is named ``"<label>_{contact}"``
(e.g. ``"LF_{contact}"``), a swinging limb just ``"<label>"``.  Use
:func:`check_contact_limbs` and :func:`set_limb_contact` instead of editing
names by hand.
"""

from __future__ import annotations

import copy
from collections.abc import Sequence

import numpy as np
import roboticstoolbox as rtb
from spatialmath import SE3

CONTACT_SUFFIX = "_{contact}"

#: Foot (tool) frame used by all the examples.  It is a pure rotation, so it
#: changes the orientation of the foot frame but not the foot position.
TOOL = SE3.Rx(np.pi / 2) * SE3.Ry(np.pi / 2) * SE3.Rz(np.pi / 2)


def dh_limb(a, alpha, d, offset=None, name: str = "limb") -> rtb.DHRobot:
    """Serial limb with revolute joints from standard DH parameters.

    ``a``, ``alpha``, ``d`` and ``offset`` hold one value per joint (lengths in
    metres, angles in radians).
    """
    a, alpha, d = (np.asarray(v, dtype=float) for v in (a, alpha, d))
    offset = np.zeros_like(a) if offset is None else np.asarray(offset, dtype=float)
    links = [
        rtb.RevoluteDH(a=a[j], alpha=alpha[j], d=d[j], offset=offset[j])
        for j in range(a.size)
    ]
    return rtb.DHRobot(links, name=name)


def layout_quadruped(W: float, L: float):
    """Limb roots at the corners of a ``W`` x ``L`` torso (LimbedEx1).

    Returns ``(root_xy, root_yaw, labels)`` with limbs ordered LF, LH, RH, RF.
    Each limb points outwards along the diagonal of the torso.
    """
    root_xy = np.array([[L / 2, W / 2], [-L / 2, W / 2], [-L / 2, -W / 2], [L / 2, -W / 2]])
    root_yaw = np.array([np.pi / 4, 3 * np.pi / 4, -3 * np.pi / 4, -np.pi / 4])
    return root_xy, root_yaw, ["LF", "LH", "RH", "RF"]


def layout_hexapod(W: float, L: float, place: Sequence[float], angle: Sequence[float]):
    """Three limbs on each side of a ``W`` x ``L`` torso (LimbedEx2, grasshopper).

    ``place[k]`` is the distance of the k-th left limb root from the front of
    the torso and ``angle[k]`` its yaw.  The right side mirrors the left one.
    Returns ``(root_xy, root_yaw, labels)`` with limbs ordered
    LF, LM, LB, RF, RM, RB.
    """
    place = np.asarray(place, dtype=float)
    angle = np.asarray(angle, dtype=float)
    x = L / 2 - place
    root_xy = np.vstack([np.column_stack([x, np.full(3, W / 2)]),
                         np.column_stack([x, np.full(3, -W / 2)])])
    root_yaw = np.concatenate([angle, -angle])
    return root_xy, root_yaw, ["LF", "LM", "LB", "RF", "RM", "RB"]


def build_limbed_robot(limbs: Sequence[rtb.DHRobot], root_xy, root_yaw, q_ref,
                       labels: Sequence[str], contact_mask, tool: SE3 = TOOL) -> list[rtb.DHRobot]:
    """Assemble a multi-limbed robot from one limb model per limb.

    The root of limb ``i`` is placed at ``root_xy[i]`` with yaw ``root_yaw[i]``
    and at the height that puts its foot on the ground (z = 0) when the limb
    is in the reference configuration ``q_ref[i]``.  ``contact_mask[i]``
    selects whether limb ``i`` starts in contact with the ground.
    """
    root_xy = np.asarray(root_xy, dtype=float)
    q_ref = np.atleast_2d(np.asarray(q_ref, dtype=float))
    robot = []
    for i, template in enumerate(limbs):
        limb = copy.deepcopy(template)
        limb.tool = tool
        limb.base = SE3(root_xy[i, 0], root_xy[i, 1], 0.0) * SE3.Rz(root_yaw[i])
        foot_z = limb.fkine(q_ref[i]).t[2]
        limb.base = SE3(root_xy[i, 0], root_xy[i, 1], -foot_z) * SE3.Rz(root_yaw[i])
        limb.name = labels[i] + (CONTACT_SUFFIX if contact_mask[i] else "")
        robot.append(limb)
    return robot


def check_contact_limbs(robot: Sequence[rtb.DHRobot]) -> np.ndarray:
    """Boolean array, ``True`` for each limb in contact with the ground."""
    return np.array([limb.name.endswith(CONTACT_SUFFIX) for limb in robot], dtype=bool)


def limb_label(limb: rtb.DHRobot) -> str:
    """Name of a limb without the contact suffix (e.g. ``"LF"``)."""
    return limb.name.removesuffix(CONTACT_SUFFIX)


def set_limb_contact(robot: Sequence[rtb.DHRobot], index: int, in_contact: bool) -> None:
    """Put limb ``index`` in contact with the ground (``True``) or lift it (``False``)."""
    limb = robot[index]
    limb.name = limb_label(limb) + (CONTACT_SUFFIX if in_contact else "")
