"""Base Manipulability Ellipsoid (BME) analysis of multi-limbed robots.

Python port of the MATLAB code in ``matlab_scripts/``.  Kinematics come from
Peter Corke's Robotics Toolbox for Python, plots from matplotlib
(``bme.plotting`` and ``bme.runner`` are imported separately, so the core can
be used without a display).
"""

from .manipulability import (
    StageResult,
    analyze_configuration,
    compute_base_ellipsoid,
    compute_grasp_matrix,
    limb_ellipsoids,
    limb_root_positions,
    translational_manipulability,
)
from .model import (
    CONTACT_SUFFIX,
    TOOL,
    build_limbed_robot,
    check_contact_limbs,
    dh_limb,
    layout_hexapod,
    layout_quadruped,
    limb_label,
    set_limb_contact,
)
from .motion import move_limb, translate_base

__all__ = [
    "CONTACT_SUFFIX", "TOOL", "StageResult", "analyze_configuration", "build_limbed_robot",
    "check_contact_limbs", "compute_base_ellipsoid", "compute_grasp_matrix", "dh_limb",
    "layout_hexapod", "layout_quadruped", "limb_ellipsoids", "limb_label",
    "limb_root_positions", "move_limb", "set_limb_contact", "translate_base",
    "translational_manipulability",
]
