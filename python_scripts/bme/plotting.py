"""Matplotlib drawing of a multi-limbed robot and its manipulability ellipsoids.

Colour convention (thesis, Section 3.3.2):

* torso: red polygon connecting the limb roots;
* support pattern: green polygon connecting the feet in contact;
* CoM projection on the ground: orange point;
* ATBVME (base ellipsoid): red;
* foot ellipsoids: blue for limbs in contact, green for swinging limbs.
"""

from __future__ import annotations

from collections.abc import Sequence

import matplotlib.pyplot as plt
import numpy as np
import roboticstoolbox as rtb
from spatialmath import SE3

from .manipulability import StageResult

LINK_COLOR = "#1f3fd1"
JOINT_COLOR = (0.7, 0.0, 0.0)
COM_COLOR = "#FF6E00"

#: name -> (elevation, azimuth, axis pointing at the viewer (hidden), subplot title)
VIEWS = {
    "3d": (30.0, -37.5, None, "perspective view"),
    "xy": (90.0, -90.0, "z", "xy view"),
    "xz": (0.0, -90.0, "y", "xz view"),
    "yz": (0.0, 0.0, "x", "yz view"),
}


def plot_ellipsoid_lines(ax, E: np.ndarray, center, color, scale: float = 1.0,
                         resolution: int = 30, linewidth: float = 0.35):
    """Wireframe of the ellipsoid ``x^T E^-1 x = 1`` centred in ``center``.

    ``E`` is the 3 x 3 ellipsoid core (e.g. ``E_base[:3, :3]``); its semi-axes
    are ``sqrt(eig(E))``, multiplied by ``scale`` for display.  A singular
    ``E`` gives a flat ellipsoid.
    """
    E = 0.5 * (np.asarray(E, dtype=float) + np.asarray(E, dtype=float).T)
    w, V = np.linalg.eigh(E)
    radii = scale * np.sqrt(np.clip(w, 0.0, None))
    u = np.linspace(0.0, 2.0 * np.pi, resolution + 1)
    v = np.linspace(0.0, np.pi, resolution + 1)
    sphere = np.stack([np.outer(np.cos(u), np.sin(v)),
                       np.outer(np.sin(u), np.sin(v)),
                       np.outer(np.ones_like(u), np.cos(v))])
    pts = np.einsum("ij,jkl->ikl", V @ np.diag(radii), sphere)
    pts += np.asarray(center, dtype=float).reshape(3, 1, 1)
    return ax.plot_wireframe(pts[0], pts[1], pts[2], color=color, linewidth=linewidth,
                             rstride=1, cstride=1)


def plot_frame(ax, T: SE3, length: float, linewidth: float = 1.5):
    """RGB arrows for the x, y, z axes of the pose ``T``."""
    o = T.t
    for axis, color in zip(T.R.T, ("r", "g", "b")):
        ax.quiver(*o, *(length * axis), color=color, linewidth=linewidth,
                  arrow_length_ratio=0.3)


def _convex_hull_xy(points: np.ndarray) -> np.ndarray:
    """Indices of the 2-D convex hull of ``points[:, :2]`` (counter-clockwise)."""
    order = sorted(range(len(points)), key=lambda k: (points[k, 0], points[k, 1]))

    def cross(o, a, b):
        return ((points[a, 0] - points[o, 0]) * (points[b, 1] - points[o, 1])
                - (points[a, 1] - points[o, 1]) * (points[b, 0] - points[o, 0]))

    lower, upper = [], []
    for k in order:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], k) <= 1e-12:
            lower.pop()
        lower.append(k)
    for k in reversed(order):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], k) <= 1e-12:
            upper.pop()
        upper.append(k)
    return np.array(lower[:-1] + upper[:-1])


def _closed(points: np.ndarray) -> np.ndarray:
    return np.vstack([points, points[:1]])


def draw_configuration(ax, robot: Sequence[rtb.DHRobot], q, T_base: SE3, result: StageResult,
                       base_scale: float = 1.0, limb_scale: float = 1.0,
                       frame_length: float = 0.08) -> None:
    """Draw limbs, frames, torso, support polygon and ellipsoids on a 3-D axes."""
    contacts = result.contacts
    feet = np.array([limb.fkine(q[i]).t for i, limb in enumerate(robot)])
    roots = np.array([limb.base.t for limb in robot])

    for i, limb in enumerate(robot):
        frames = limb.fkine_all(q[i])
        pts = np.vstack([np.array([F.t for F in frames]), feet[i]])
        ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], color=LINK_COLOR, linewidth=3.0,
                solid_capstyle="round")
        ax.scatter(pts[:-2, 0], pts[:-2, 1], pts[:-2, 2], color=JOINT_COLOR, s=18,
                   depthshade=False)
        plot_frame(ax, limb.base, frame_length)                    # limb root frame
        plot_frame(ax, limb.fkine(q[i]), 0.6 * frame_length, 1.0)  # foot frame
    plot_frame(ax, T_base, frame_length)                           # torso frame

    # torso polygon: limb roots in angular order around their centroid
    centre = roots[:, :2].mean(axis=0)
    order = np.argsort(np.arctan2(roots[:, 1] - centre[1], roots[:, 0] - centre[0]))
    torso = _closed(roots[order])
    ax.plot(torso[:, 0], torso[:, 1], torso[:, 2], color="r", linewidth=1.5)

    # support polygon: convex hull of the feet in contact
    contact_feet = feet[contacts]
    if len(contact_feet) >= 3:
        support = _closed(contact_feet[_convex_hull_xy(contact_feet)])
    else:
        support = contact_feet
    if len(support) >= 2:
        ax.plot(support[:, 0], support[:, 1], support[:, 2], color="g", linewidth=1.5)

    # CoM (torso origin) projected on the ground
    ground_z = contact_feet[:, 2].mean() if len(contact_feet) else 0.0
    ax.scatter([T_base.t[0]], [T_base.t[1]], [ground_z], color=COM_COLOR, s=60,
               depthshade=False)

    # ATBVME: core expressed in the base frame, rotated into the world frame
    R = T_base.R
    plot_ellipsoid_lines(ax, R @ result.E_base[:3, :3] @ R.T, T_base.t, "r", base_scale)
    for i in range(len(robot)):
        plot_ellipsoid_lines(ax, result.E_limbs[i, :3, :3], feet[i],
                             "b" if contacts[i] else "g", limb_scale)


def stage_figure(robot: Sequence[rtb.DHRobot], q, T_base: SE3, result: StageResult,
                 workspace: Sequence[float], views: Sequence[str] = ("3d", "xy", "xz", "yz"),
                 base_scale: float = 1.0, limb_scale: float = 1.0,
                 frame_length: float = 0.08):
    """Figure with one 3-D subplot per view (perspective, xy, xz, yz)."""
    ncols = 2 if len(views) > 1 else 1
    nrows = int(np.ceil(len(views) / ncols))
    fig = plt.figure(figsize=(7.0 * ncols, 5.6 * nrows))
    xlim, ylim, zlim = workspace[0:2], workspace[2:4], workspace[4:6]
    for k, view in enumerate(views):
        elev, azim, hidden, subtitle = VIEWS[view]
        ax = fig.add_subplot(nrows, ncols, k + 1, projection="3d")
        draw_configuration(ax, robot, q, T_base, result, base_scale, limb_scale, frame_length)
        ax.set_xlim(*xlim)
        ax.set_ylim(*ylim)
        ax.set_zlim(*zlim)
        ax.view_init(elev=elev, azim=azim)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.set_zlabel("z [m]")
        aspect = (xlim[1] - xlim[0], ylim[1] - ylim[0], zlim[1] - zlim[0])
        if hidden is None:
            ax.set_box_aspect(aspect)
        else:
            # orthographic 2-D view: hide the axis that points at the viewer
            ax.set_proj_type("ortho")
            ax.set_box_aspect(aspect, zoom=1.3)
            getattr(ax, f"set_{hidden}ticks")([])
            getattr(ax, f"set_{hidden}label")("")
        ax.set_title(subtitle)
    fig.suptitle(f"{result.label}\nbase translational manipulability "
                 f"$w_t$ = {result.w_base:.4g}", fontsize=13)
    fig.tight_layout()
    return fig
