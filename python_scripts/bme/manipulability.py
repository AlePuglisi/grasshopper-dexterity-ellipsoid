"""Base Manipulability Ellipsoid (BME) of a multi-limbed robot.

Notation follows Chapter 3.3 of the thesis (eqs. 3.13-3.24):

* ``G`` (``W`` in the thesis) is the 6 x 6N grasp matrix mapping the wrenches
  at the limb roots to the wrench at the torso (eq. 3.14).
* ``Ja`` maps all the joint velocities to the absolute torso twist (eq. 3.19).
* ``E_base = Ja Ja^T`` is the core of the absolute base velocity
  manipulability ellipsoid (ABVME, eq. 3.21); its top-left 3 x 3 block is the
  core of the translational one (ATBVME, eq. 3.24).

With joint velocity limits ``Q_lim = diag(qdot_max)`` the joint velocities
are normalised as in eq. 3.26, i.e. every Jacobian is right-multiplied by
``Q_lim``.
"""

from __future__ import annotations

from dataclasses import dataclass
from collections.abc import Sequence

import numpy as np
import roboticstoolbox as rtb
from spatialmath import SE3

from .model import check_contact_limbs, limb_label


def _blkdiag(R: np.ndarray) -> np.ndarray:
    Z = np.zeros((3, 3))
    return np.block([[R, Z], [Z, R]])


def _joint_scaling(robot: Sequence[rtb.DHRobot], Q_lim) -> np.ndarray:
    n_total = sum(limb.n for limb in robot)
    if Q_lim is None:
        return np.eye(n_total)
    Q_lim = np.asarray(Q_lim, dtype=float)
    if Q_lim.shape != (n_total, n_total):
        raise ValueError(f"Q_lim must be {n_total}x{n_total}, got {Q_lim.shape}")
    return Q_lim


def limb_root_positions(robot: Sequence[rtb.DHRobot], T_base: SE3) -> np.ndarray:
    """N x 3 array of limb-root positions expressed in the torso (base) frame."""
    T_inv = T_base.inv()
    return np.array([(T_inv * limb.base).t for limb in robot])


def compute_grasp_matrix(r_roots: np.ndarray, contacts: Sequence[bool]) -> np.ndarray:
    """Grasp matrix ``G`` (6 x 6N), eq. 3.14.

    Each limb in contact contributes the block ``[[I, 0], [S(r), I]]``, where
    ``S(r)`` is the skew-symmetric matrix of its root position ``r`` (base
    frame).  Limbs not in contact contribute a zero block.
    """
    blocks = []
    for r, in_contact in zip(np.asarray(r_roots, dtype=float), contacts):
        if in_contact:
            S = np.array([[0.0, -r[2], r[1]], [r[2], 0.0, -r[0]], [-r[1], r[0], 0.0]])
            blocks.append(np.block([[np.eye(3), np.zeros((3, 3))], [S, np.eye(3)]]))
        else:
            blocks.append(np.zeros((6, 6)))
    return np.hstack(blocks)


def compute_base_ellipsoid(robot: Sequence[rtb.DHRobot], q, G: np.ndarray, T_base: SE3,
                           Q_lim=None) -> tuple[np.ndarray, np.ndarray]:
    """Core ``E_base`` (6 x 6) of the absolute base velocity ellipsoid, and ``Ja``.

    For a limb ``i`` in contact, with its foot fixed on the ground, the torso
    moves opposite to the foot relative to the root.  Its Jacobian is the
    foot Jacobian rotated into the base frame and negated (eq. 3.16)::

        J_i = -blkdiag(R, R)^T @ jacobe(q_i),   R = rotation of T_foot^-1 * T_base

    The block-diagonal ``J`` (eq. 3.17) is scaled by ``Q_lim``, then
    ``Ja = (J^T pinv(G))^T`` and ``E_base = Ja Ja^T``.  ``E_base`` is expressed
    in the base frame.
    """
    contacts = check_contact_limbs(robot)
    Q = _joint_scaling(robot, Q_lim)
    n_total = Q.shape[0]
    J_full = np.zeros((6 * len(robot), n_total))
    col = 0
    for i, limb in enumerate(robot):
        if contacts[i]:
            T_foot_base = limb.fkine(q[i]).inv() * T_base
            J_full[6 * i:6 * i + 6, col:col + limb.n] = (
                -_blkdiag(T_foot_base.R).T @ limb.jacobe(q[i]))
        col += limb.n
    J_full = J_full @ Q
    Ja = (J_full.T @ np.linalg.pinv(G)).T
    return Ja @ Ja.T, Ja


def limb_ellipsoids(robot: Sequence[rtb.DHRobot], q, Q_lim=None) -> np.ndarray:
    """Velocity manipulability ellipsoid core of each foot, ``(N, 6, 6)``.

    Each limb is treated as a manipulator with a fixed root:
    ``E_i = J0_i Q_i (J0_i Q_i)^T`` with the world-frame Jacobian ``J0_i``.
    """
    Q = _joint_scaling(robot, Q_lim)
    E = np.zeros((len(robot), 6, 6))
    col = 0
    for i, limb in enumerate(robot):
        J = limb.jacob0(q[i]) @ Q[col:col + limb.n, col:col + limb.n]
        E[i] = J @ J.T
        col += limb.n
    return E


def translational_manipulability(E: np.ndarray) -> float:
    """Yoshikawa manipulability of the translational part, ``sqrt(det(E[:3, :3]))``."""
    return float(np.sqrt(max(np.linalg.det(E[:3, :3]), 0.0)))


def _orient_axis(v: np.ndarray) -> np.ndarray:
    """An ellipsoid axis has no sign: make its first clear component (z, then x, then y) positive."""
    for k in (2, 0, 1):
        if abs(v[k]) > 1e-6:
            return v if v[k] > 0 else -v
    return v


def _format_axis(v: np.ndarray) -> str:
    v = np.where(np.abs(v) < 5e-4, 0.0, v)   # no "-0.000"
    return "[" + " ".join(f"{c:.3f}" for c in v) + "]"


@dataclass
class StageResult:
    """Everything computed for one robot configuration."""

    label: str
    contacts: np.ndarray
    r_roots: np.ndarray
    G: np.ndarray
    E_base: np.ndarray          #: 6 x 6, base frame
    Ja: np.ndarray
    E_limbs: np.ndarray         #: N x 6 x 6, world frame
    w_base: float               #: translational manipulability of the base
    w_limbs: np.ndarray         #: translational manipulability of each foot
    major_axis: np.ndarray      #: direction of the longest ATBVME axis (world frame)
    major_unique: bool          #: False when the two longest semi-axes are equal
    minor_axis: np.ndarray      #: direction of the shortest ATBVME axis (world frame)
    axis_ratio: float           #: longest / shortest ATBVME semi-axis


def analyze_configuration(robot: Sequence[rtb.DHRobot], q, T_base: SE3, Q_lim=None,
                          label: str = "", verbose: bool = True) -> StageResult:
    """Compute the base and limb ellipsoids of one configuration and print a summary."""
    contacts = check_contact_limbs(robot)
    r_roots = limb_root_positions(robot, T_base)
    G = compute_grasp_matrix(r_roots, contacts)
    E_base, Ja = compute_base_ellipsoid(robot, q, G, T_base, Q_lim)
    E_limbs = limb_ellipsoids(robot, q, Q_lim)

    Et = 0.5 * (E_base[:3, :3] + E_base[:3, :3].T)
    eigval, eigvec = np.linalg.eigh(Et)
    eigval = np.clip(eigval, 0.0, None)
    major = _orient_axis(T_base.R @ eigvec[:, -1])
    minor = _orient_axis(T_base.R @ eigvec[:, 0])
    # with two equal longest semi-axes (e.g. a symmetric stance) any direction in
    # their plane is a longest axis, so the plane (normal = minor axis) is reported
    major_unique = bool(eigval[-2] < (1.0 - 1e-6) * eigval[-1])
    ratio = np.sqrt(eigval[-1] / eigval[0]) if eigval[0] > 1e-15 else np.inf

    result = StageResult(
        label=label, contacts=contacts, r_roots=r_roots, G=G, E_base=E_base, Ja=Ja,
        E_limbs=E_limbs, w_base=translational_manipulability(E_base),
        w_limbs=np.array([translational_manipulability(E) for E in E_limbs]),
        major_axis=major, major_unique=major_unique, minor_axis=minor, axis_ratio=float(ratio),
    )
    if verbose:
        print_result(robot, result)
    return result


def print_result(robot: Sequence[rtb.DHRobot], result: StageResult) -> None:
    print(f"\n=== {result.label} ===")
    print(f"  Base translational manipulability  w_t = {result.w_base:.6g}")
    if result.major_unique:
        axis = f"major axis (world) = {_format_axis(result.major_axis)}"
    else:
        axis = f"two equal major axes, normal to {_format_axis(result.minor_axis)} (world)"
    print(f"  ATBVME {axis},  axis ratio = {result.axis_ratio:.3g}")
    for limb, in_contact, w in zip(robot, result.contacts, result.w_limbs):
        state = "contact" if in_contact else "swing"
        print(f"    limb {limb_label(limb):<3} [{state:<7}]  w_t = {w:.6g}")
