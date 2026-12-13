# grasshopper-dexterity-ellipsoid

A dexterity index for the base (torso) of multi-limbed systems, the **Base Manipulability Ellipsoid (BME)**, evaluated on the bio-inspired case study of a jumping grasshopper.

<p align="center">
  <img width="750" src="./assets/grasshopper_ellipsoid.png" alt="Grasshopper ellipsoid">
  <br>
  <em>Grasshopper Absolute Translational Base Velocity Manipulability Ellipsoid (ATBVME) in different (rear) jumping limb configurations. Red = system base/torso, blue = limb in contact with the ground (active), green = limb not in contact (not used in the motion).</em>
</p>

The BME measures how easily a multi-limbed system can translate and rotate its base in 3D space, given the joint state of its limbs. It extends Yoshikawa's manipulability ellipsoid from a manipulator's end effector to the base of a limbed robot, through the duality between a limbed robot with fixed feet and several arms cooperating to move an object. It can be split into a translational and a rotational part, and it can be computed for velocities (differential kinematics) or forces (statics). This repository uses the **Absolute Translational Base Velocity Manipulability Ellipsoid (ATBVME)**. Its longest axis is the direction in which the limbs can move the torso fastest, which for the grasshopper is the jumping direction.

I developed the BME for robotics research, and evaluated it on a grasshopper to check that it can be interpreted: the ellipsoid should point where the insect jumps. The theory and these results are in Chapter 3.3 of my Master's thesis: [Motion Control and Manipulability Analysis of LIMBERO-GRIEEL: a Multimodal Limbed Robot for Unstructured Environments](https://github.com/AlePuglisi/master-thesis-multimodal-limbed-robot).

The repository has the same analysis in two languages:

- **MATLAB** (`matlab_scripts/`): the original implementation, cleaned up for MATLAB R2024a and [Peter Corke's Robotics Toolbox for MATLAB](https://petercorke.com/toolboxes/robotics-toolbox/) (RTB 10.x).
- **Python** (`python_scripts/`): an equivalent port using the [Robotics Toolbox for Python](https://github.com/petercorke/robotics-toolbox-python), spatialmath and matplotlib, so the analysis runs without a MATLAB license.

Both run three examples. The grasshopper is the main case study. The two robot examples, LimbedEx1 and LimbedEx2, show the theory on generic limbed robots.

| Example | Structure | Thesis | MATLAB | Python |
|---|---|---|---|---|
| Grasshopper | 6 legs × 3 DOF (front, mid, back), joint velocity limits | §3.3.3, Figs. 3.22–3.28 | `Grasshopper_Manipulability.m` | `grasshopper_manipulability.py` |
| LimbedEx1 | quadruped, 4 anthropomorphic 3-DOF limbs | §3.3.2, Figs. 3.11–3.14 | `Ex1_Quadruped_Manipulability.m` | `ex1_quadruped_manipulability.py` |
| LimbedEx2 | hexapod, 6 limbs of the same design | §3.3.2, Figs. 3.16–3.19 | `Ex2_Hexapod_Manipulability.m` | `ex2_hexapod_manipulability.py` |

## Repository structure

```
grasshopper-dexterity-ellipsoid/
├── matlab_scripts/
│   ├── Grasshopper_Manipulability.m      # example scripts, one %% section per stage
│   ├── Ex1_Quadruped_Manipulability.m
│   ├── Ex2_Hexapod_Manipulability.m
│   └── functions/                        # model, BME computation, motion, plotting
├── python_scripts/
│   ├── grasshopper_manipulability.py     # example scripts, same stages as MATLAB
│   ├── ex1_quadruped_manipulability.py
│   ├── ex2_hexapod_manipulability.py
│   ├── requirements.txt
│   └── bme/                              # Python package: the same functions
│       ├── model.py                      #   limbs from DH parameters, robot assembly, contacts
│       ├── manipulability.py             #   grasp matrix, base and foot ellipsoids, indices
│       ├── motion.py                     #   torso translation and swing-limb motion (IK)
│       ├── plotting.py                   #   matplotlib drawing
│       └── runner.py                     #   command line of the example scripts
└── assets/
```

## Quick start

### Python

Python 3.10 or newer:

#### With venv

Set up the environment

```bash
cd python_scripts
python -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -r requirements.txt
```

Run the script

```bash
python grasshopper_manipulability.py
```

#### With conda

You can alternatively use conda or any other python environment manager, installing the dependency in `requirements.txt`

Set up the environment

```bash
conda create -n dext_ellipsoid python=3.11
conda activate dext_ellipsoid
pip install -r requirements.txt
```

Run the script

```bash
python grasshopper_manipulability.py
```

Each stage prints its indices and opens a figure with four views: perspective, xy, xz and yz. Close the window to go on to the next stage. Options:

| Option | Effect |
|---|---|
| `--save-dir DIR` | save one PNG per stage in `DIR` (e.g. `figures/grasshopper`) |
| `--no-show` | don't open windows; use it with `--save-dir` |
| `--views 3d,xz` | choose the views in each figure, from `3d`, `xy`, `xz`, `yz` |
| `--velocity-limits` | Ex1 and Ex2 only: scale by joint velocity limits (see [Notes](#notes-on-reproducing-the-thesis-figures)) |

For example, to save all the grasshopper figures without opening windows:

```bash
python grasshopper_manipulability.py --save-dir figures/grasshopper --no-show
```

### MATLAB

1. Install Peter Corke's **Robotics Toolbox for MATLAB** (RTB 10.x) and the **Spatial Math Toolbox** it uses. They are available from MATLAB's Add-On Explorer, [petercorke.com](https://petercorke.com/toolboxes/robotics-toolbox/) or [GitHub](https://github.com/petercorke/robotics-toolbox-matlab). No MathWorks toolbox is needed.
2. Open a script in `matlab_scripts/` and press **Run**, or type its name with `matlab_scripts` as the current folder:

   ```matlab
   Grasshopper_Manipulability
   ```

The scripts add `functions/` to the path themselves. Each stage is a `%%` section that prints its indices, draws the figure and waits for a key press in the Command Window. To save the figures, set `opts.save_dir` (e.g. `'figures/grasshopper'`) at the top of the script. In Ex1 and Ex2, `use_velocity_limits = true` gives the same scaling as `--velocity-limits`.

The scripts start by calling `check_toolbox`, which stops with a message in two cases:
- RTB is missing.
- Another toolbox's `rotx`/`roty`/`rotz` shadows RTB's. For example, the Phased Array System Toolbox's versions work in degrees, which would silently corrupt every pose. To fix this, move RTB to the top of the path (`which rotz -all`).

## The examples

### Grasshopper (thesis §3.3.3)

The model has 6 legs with 3 joints each: body-to-coxa (B2C), coxa-to-femur (C2F) and femur-to-tibia (F2T). Each leg type has its own DH parameters (thesis Table 3.2):

| Legs | $a_2$ [m] | $a_3$ [m] |
|---|---|---|
| front | 0.08 | 0.06 |
| mid | 0.10 | 0.08 |
| back | 0.20 | 0.18 |

All legs have α = [−π/2, 0, 0]. The torso is 0.10 m × 0.50 m. Front and mid legs are fixed at q = [0°, −30°, 120°].

The back legs' fast F2T joint drives the jump. To model this, the joint velocities are scaled by limits $\dot q_{lim}$ (eq. 3.26), giving a hyper-ellipsoid in joint space instead of Yoshikawa's unit sphere:
- front and mid legs: [0.8, 0.8, 0.8];
- back legs: [1.0, 1.0, 5.0].

The script runs these stages (back-leg angles [B2C, C2F, F2T]; the right leg mirrors the left one). The output columns are the translational manipulability $w_t$, the direction of the longest ATBVME axis (world frame) and the ratio of the longest to the shortest semi-axis:

| Stage | Back legs | Thesis | $w_t$ | Longest axis | Ratio |
|---|---|---|---|---|---|
| 1) jumping configuration | [−15°, −35°, 160°] | Fig. 3.22 | 2.97e-4 | [0.70, 0, 0.71] | 11.7 |
| 2) C2F/F2T sensitivity | [−15°, −30°, 160°] | Fig. 3.23a-b | 2.93e-4 | [0.66, 0, 0.75] | 11.8 |
| | [−15°, −20°, 170°] | Fig. 3.23c | 1.99e-4 | [0.41, 0, 0.91] | 13.7 |
| | [−15°, −20°, 50°] | Fig. 3.23d | 6.68e-4 | [−0.59, 0, 0.81] | 3.6 |
| 2) B2C sensitivity (wider legs) | [−15°, −40°, 160°] | Fig. 3.24 | 3.00e-4 | [0.75, 0, 0.66] | 11.4 |
| | [−70°, −40°, 160°] | Fig. 3.24 | 6.20e-4 | [0, 1, 0] | 7.6 |
| 2) asymmetric back legs | left [−15°, −40°, 120°], right F2T 160° | Fig. 3.25 | 7.22e-4 | [0.90, 0.01, 0.45] | 6.45 |
| 3) left back leg not in contact | [−15°, −40°, 160°] | Fig. 3.26a,c | 1.54e-4 | [0.77, 0.21, 0.60] | 7.92 |
| 3) right back leg not in contact | [−15°, −40°, 160°] | Fig. 3.26b,d | 1.54e-4 | [0.77, −0.21, 0.60] | 7.92 |
| 4) both back legs not in contact | [−15°, −40°, 160°] | Fig. 3.27 | 3.21e-5 | ≈ isotropic | 1.03 |
| 5) CoM at the midpoint of the back legs | [−15°, −40°, 160°] | Fig. 3.28 | 6.33e-4 | [−1.00, 0, 0.05] | 3.8 |

The script also runs |B2C| = 25° and 45°, which lie between the two B2C rows shown.

How to read the results, as discussed in the thesis:
- **Jumping configuration:** the ATBVME is long and thin (ratio ≈ 12), and its longest axis points forward and up, along the jump.
- **Sensitivity:** changing C2F and F2T tilts this axis, and extending the tibia (F2T = 50°) makes the ellipsoid much rounder (ratio 3.6).
- **Wider back legs:** they spread the capability over a wider range of directions, and at |B2C| = 70° the longest axis is lateral.
- **Losing one back leg:** the axis tilts sideways, towards the side of the missing leg, because only the remaining leg pushes.
- **Losing both back legs:** the ellipsoid is small and almost isotropic, with no jumping direction left.

### LimbedEx1: quadruped (thesis §3.3.2)

The quadruped has four anthropomorphic 3-DOF limbs at the corners of a 0.45 m × 0.45 m torso, in the order LF, LH, RH, RF. Their DH parameters (Table 3.1) are a = [0, 0.35, 0.35], α = [−π/2, 0, 0] and d = [0.1, 0, 0]. All limbs start in the walking configuration $q_W$ = [0, −π/6, 2π/3]. The stages are:
- the walking configuration (Fig. 3.11);
- torso raised to z = 0.2 and 0.4 (Fig. 3.12);
- torso moved in x and y at z = 0.1 (Fig. 3.13);
- limb LF raised by 0.15 m, before and after moving the torso to x = y = −0.1 (Fig. 3.14).

The torso moves with the feet in contact kept fixed on the ground (inverse kinematics). The limb that is not in contact becomes green and drops out of the base ellipsoid.

### LimbedEx2: hexapod (thesis §3.3.2)

The hexapod has the same limbs, three on each side of a 0.45 m × 0.45 m torso, in the order LF, LM, LB, RF, RM, RB. The stages are:
- the walking configuration (Fig. 3.16);
- torso at z = 0.2 and 0.4 (Fig. 3.17);
- torso at (x, y, z) = (−0.2, 0.1, 0.15) (Fig. 3.18);
- LF and RF raised, before and after moving the torso to x = −0.2 (Fig. 3.19a-d);
- LF, LB and RM raised, which leaves a tripod gait stance (Fig. 3.19e-f).

## How the BME is computed

Thesis §3.3.1 has the full derivation. The code implements it as follows.

**Assumptions.**
- The feet in contact don't move and don't penetrate the ground.
- The limb roots are rigidly attached to the torso.

The robot therefore behaves like several arms holding one object. Each foot plays the role of an arm's base, and the torso plays the role of the grasped object.

**Grasp matrix** (eq. 3.14). $d_j$ is the position of limb $j$'s root in the torso frame, and $S(\cdot)$ is the skew-symmetric matrix:

```math
W = [\,W_1 \;\cdots\; W_N\,] \in \mathbb{R}^{6\times 6N},\qquad
W_j = \begin{bmatrix} I_3 & 0 \\ S(d_j) & I_3 \end{bmatrix}\ \text{if limb } j \text{ is in contact},\qquad W_j = 0\ \text{otherwise}
```

**Limb Jacobians at the root, in the torso frame** (eq. 3.16). ${}^{f_j}J_j$ is the limb's Jacobian in the foot frame (`jacobe`), and ${}^bR_{f_j}$ the foot orientation seen from the torso. The sign is minus because, with the foot fixed, the root moves opposite to how the foot would move relative to the root:

```math
{}^bJ_j(q_j) = -\begin{bmatrix} {}^bR_{f_j} & 0 \\ 0 & {}^bR_{f_j} \end{bmatrix} {}^{f_j}J_j(q_j),\qquad
J = \mathrm{blkdiag}\big({}^bJ_1, \dots, {}^bJ_N\big)\, Q_{lim}
```

$Q_{lim} = \mathrm{diag}(\dot q_{lim})$ maps the normalised joint velocities $\tilde{\dot q}$, with $\lVert\tilde{\dot q}\rVert \le 1$, to the real ones $\dot q = Q_{lim}\tilde{\dot q}$ (eq. 3.26). Without limits, $Q_{lim} = I$.

**Base Jacobian and ellipsoid** (eqs. 3.18–3.24). From the statics $\tau = J^T W^\dagger h_a$ and kinetostatic duality:

```math
J_a = \big(W^\dagger\big)^T J,\qquad
E_a = J_a J_a^T = \begin{bmatrix} E_{Ta} & E_{TRa} \\ E_{TRa}^T & E_{Ra} \end{bmatrix},\qquad
\dot p_a^T E_{Ta}^{-1}\, \dot p_a = 1 \ \ \text{(ATBVME)}
```

The ATBVME's semi-axes are $\sqrt{\lambda_i(E_{Ta})}$, along the eigenvectors of $E_{Ta}$. The scripts print:
- the Yoshikawa-style index $w_t = \sqrt{\det E_{Ta}}$;
- the direction of the longest axis;
- the ratio between the longest and shortest semi-axes.

**Foot ellipsoids.** Each limb's ellipsoid is computed at its foot, in the world frame, from the translational rows of `jacob0` scaled by the limb's block of $Q_{lim}$. Blue means the foot is in contact and green means it is not.

**Where the equations are in the code:**

| Equation | MATLAB | Python |
|---|---|---|
| $W$ | `compute_grasp_matrix` | `compute_grasp_matrix` |
| $E_a$ and $J_a$ | `compute_base_ellipsoid` | `compute_base_ellipsoid` |
| foot ellipsoids | `limb_ellipsoids` | `limb_ellipsoids` |

`analyze_configuration` runs all three for one configuration and returns the results: a struct in MATLAB, a `StageResult` in Python.

## Using it on your own robot

The examples are short scripts built on the functions below. A different robot needs:
- one limb model from its DH parameters;
- the positions and yaw angles of the limb roots on the torso;
- a joint configuration.

The two listings do the same thing: build LimbedEx1, raise the torso, lift one foot and analyse the result.

**Python** (run from `python_scripts/`, or add it to `sys.path`):

```python
import numpy as np
from spatialmath import SE3
from bme import (dh_limb, layout_quadruped, build_limbed_robot, translate_base,
                 move_limb, set_limb_contact, analyze_configuration)
from bme.plotting import stage_figure

# 3-DOF limb from standard DH parameters (LimbedEx1, Table 3.1)
limb = dh_limb(a=[0, 0.35, 0.35], alpha=[-np.pi / 2, 0, 0], d=[0.1, 0, 0])

# four limbs at the corners of a 0.45 m x 0.45 m torso, all feet on the ground
root_xy, root_yaw, labels = layout_quadruped(W=0.45, L=0.45)     # LF, LH, RH, RF
q = np.tile([0, -np.pi / 6, 2 * np.pi / 3], (4, 1))               # one row per limb
robot = build_limbed_robot([limb] * 4, root_xy, root_yaw, q, labels, [True] * 4)
T_base = SE3(0, 0, robot[0].base.t[2])                            # torso frame

# move: raise the torso by 0.1 m (feet fixed), then lift LF by 0.15 m
q, T_base = translate_base(robot, q, T_base, [0, 0, 0.1])
set_limb_contact(robot, 0, False)
q = move_limb(robot, q, 0, [0, 0, 0.15])

# analyse: optional joint-velocity limits, one diagonal entry per joint (limb by limb)
Q_lim = np.diag(np.tile([0.8, 1.8, 2.5], 4))
res = analyze_configuration(robot, q, T_base, Q_lim, label="my robot")
print(res.w_base, res.major_axis)          # index and preferred direction
E_t = res.E_base[:3, :3]                   # ATBVME core (torso frame)

fig = stage_figure(robot, q, T_base, res, workspace=[-0.8, 0.8, -0.8, 0.8, -0.3, 0.9],
                   limb_scale=0.25)
fig.savefig("my_robot.png")
```

**MATLAB:**

```matlab
addpath('matlab_scripts/functions')

% 3-DOF limb from standard DH parameters (LimbedEx1, Table 3.1)
limb = dh_limb([0 0.35 0.35], [-pi/2 0 0], [0.1 0 0]);

% four limbs at the corners of a 0.45 m x 0.45 m torso, all feet on the ground
[root_xy, root_yaw, labels] = layout_quadruped(0.45, 0.45);      % LF, LH, RH, RF
q = repmat([0 -pi/6 2*pi/3], 4, 1);                               % one row per limb
ROBOT = build_limbed_robot(repmat({limb}, 1, 4), root_xy, root_yaw, q, labels, true(1, 4));
T_base = transl(0, 0, ROBOT(1).base.t(3));                        % torso frame

% move: raise the torso by 0.1 m (feet fixed), then lift LF by 0.15 m
[q, T_base] = translate_base(ROBOT, q, T_base, [0 0 0.1]);
ROBOT = set_limb_contact(ROBOT, 1, false);
q = move_limb(ROBOT, q, 1, [0 0 0.15]);

% analyse and draw: optional joint-velocity limits, one entry per joint (limb by limb)
Q_lim = diag(repmat([0.8 1.8 2.5], 1, 4));
opts = struct('workspace', [-0.8 0.8 -0.8 0.8 -0.3 0.9], 'base_scale', 1, ...
              'limb_scale', 0.25, 'frame_length', 0.08, 'save_dir', '');
figure;
res = show_stage(ROBOT, q, T_base, Q_lim, opts, 'my robot');
E_t = res.E_base(1:3,1:3);                                        % ATBVME core (torso frame)
```

Both print the same result:

```
=== my robot ===
  Base translational manipulability  w_t = 0.0523733
  ATBVME major axis (world) = [0.707 -0.707 0.000],  axis ratio = 1.6
    limb LF  [swing  ]  w_t = 0.110635
    limb LH  [contact]  w_t = 0.126807
    ...
```

For a hexapod or the grasshopper, use `layout_hexapod(W, L, place, angle)` (order LF, LM, LB, RF, RM, RB) and pass one limb model per limb, as the grasshopper script does for its front, mid and back legs. You can also write `root_xy` and `root_yaw` directly for any other layout.

### Conventions

- **Robot.** A robot is a list of limbs: a 1×N `SerialLink` array in MATLAB, a list of `DHRobot` in Python. Each limb's `base` is its root pose in the world frame. The torso isn't an object: its pose `T_base` (a 4×4 matrix or an `SE3`) is passed around separately.
- **Joints.** `q` is an N × n matrix with one row per limb, in the same order as the robot. All limbs have n joints.
- **Contact.** A limb is in contact when its name ends in `_{contact}`, for example `LF_{contact}`. Use `set_limb_contact` to lift a limb or put it down, and `check_contact_limbs` to read the contact state.
- **Joint velocity limits.** `Q_lim` is a diagonal matrix of size N·n: all of limb 1's joints, then limb 2's, and so on. An empty `Q_lim` (`[]` in MATLAB, `None` in Python) means the unit joint sphere.
- **Torso motion.** `translate_base(robot, q, T_base, dp)` moves the torso by `dp`, in the torso frame. Limbs in contact keep their feet in place through inverse kinematics; limbs not in contact move rigidly with the torso.
- **Swing limbs.** `move_limb(robot, q, i, dp)` moves the foot of limb `i` by `dp`, in the world frame (position-only inverse kinematics).
- **Inverse kinematics failure.** If IK fails, both functions stop with an error.

### Function reference

| Purpose | MATLAB (`matlab_scripts/functions/`) | Python (`bme`) |
|---|---|---|
| limb from standard DH parameters | `dh_limb` | `dh_limb` |
| limb root positions and yaw angles | `layout_quadruped`, `layout_hexapod` | `layout_quadruped`, `layout_hexapod` |
| place the limbs, feet on the ground | `build_limbed_robot` | `build_limbed_robot` |
| contact state | `check_contact_limbs`, `set_limb_contact`, `limb_label` | same names |
| grasp matrix | `limb_root_positions`, `compute_grasp_matrix` | same names |
| base ellipsoid $E_a$, $J_a$ | `compute_base_ellipsoid` | `compute_base_ellipsoid` |
| foot ellipsoids | `limb_ellipsoids` | `limb_ellipsoids` |
| $w_t = \sqrt{\det E_{T}}$ | `translational_manipulability` | `translational_manipulability` |
| everything for one configuration, plus printout | `analyze_configuration` | `analyze_configuration` |
| torso translation and swing-limb motion | `translate_base`, `move_limb` (`solve_limb_ik`) | `translate_base`, `move_limb` |
| drawing | `draw_configuration`, `plot_robot`, `plot_ellipsoid_lines` | `bme.plotting`: `draw_configuration`, `stage_figure`, `plot_ellipsoid_lines` |
| one example stage: analyse, draw, save | `show_stage` | `bme.runner.ExampleRunner.stage` |
| toolbox check, cleanup of old limbs | `check_toolbox`, `release_robot` | – |

## Notes on reproducing the thesis figures

- **Back-leg F2T limit.** The thesis text (§3.3.3) gives 4.0 for the grasshopper's back-leg F2T velocity limit, but its figures were produced with 5.0. For example, the ATBVME semi-major axis in Fig. 3.23b is about 0.26 m, which needs 5.0; with 4.0 it would be 0.21 m. The scripts use 5.0. The ellipsoid directions depend only on the ratios between the limits.
- **Joint velocity limits in Ex1 and Ex2.** The thesis figures for LimbedEx1 and LimbedEx2 use the unit joint sphere, which is the scripts' default. As §3.3.4 notes, the grasshopper's scaling approach was also tested on these robots, so it's available as an option: `--velocity-limits` in Python, `use_velocity_limits = true` in MATLAB. The limits are [0.8, 1.8, 2.5] for Ex1 and [1.5, 2, 3] for Ex2.
- **Drawn sizes.** The drawn ellipsoids are scaled for readability, with semi-axes multiplied by `base_scale` and `limb_scale` (e.g. the grasshopper legs by 0.2). The printed indices are not scaled.
- **Equal longest axes.** When the two longest semi-axes are equal, as in the symmetric quadruped stances, there is no single longest axis. The scripts then print the normal of the plane those two axes span.
- **Frames.** $E_a$ is expressed in the torso frame and drawn rotated into the world frame. In all the examples the torso only translates, so the two frames have the same orientation.

## Changes from the thesis code

This repository keeps only the code needed for the BME analysis of the grasshopper and the two examples. The LIMBERO-GRIEEL scripts, the URDF-based models and the experiment-plotting scripts are part of the [thesis repository](https://github.com/AlePuglisi/master-thesis-multimodal-limbed-robot).

Compared with the code used for the thesis:
- **Structure:** the scripts and functions were reorganised into one script per example and one function per task. Both quadruped and hexapod robots are now built by the same `build_limbed_robot`.
- **`move_limb`:** it now applies the displacement in the world frame, as documented. The old version rotated it twice, which made no difference for the vertical lifts used in the examples.
- **Support polygon:** it is now the convex hull of all the feet in contact. The hexapod version used to draw only the first three feet.
- **Inverse kinematics:** if it fails, the code now stops with an error instead of continuing with an empty solution.
- **Same results:** the base and foot ellipsoids are the same as in the thesis code. The Python port matches a line-by-line port of the original MATLAB code to within about 1e-10 (relative).

## How to Cite

Please if you use some results or tools from this research, cite this work as:

```bibtex
@mastersthesis{puglisi2025limberogrieel,
  author    = {Puglisi, Alessandro},
  title     = {Motion control and manipulability analysis of {LIMBERO-GRIEEL}: a multimodal limbed robot for unstructured environments},
  school    = {Politecnico di Milano},
  year      = {2025},
  type      = {Master's thesis},
  note      = {Supervisor: Luca Bascetta. Co-supervisor: Kazuya Yoshida},
  url       = {https://hdl.handle.net/10589/235457}
}
```

## References and Acknowledgments

The implementation of this work has been possible thanks to the incredible [robotics_toolbox](https://petercorke.com/toolboxes/robotics-toolbox/) by Peter Corke ([Python GitHub](https://github.com/petercorke/robotics-toolbox-python) - [MATLAB GitHub](https://github.com/petercorke/robotics-toolbox-matlab)).

```bibtex
@ARTICLE{pcorke_rtb_m,
  author={Corke, P.I.},
  journal={IEEE Robotics & Automation Magazine},
  title={A robotics toolbox for MATLAB},
  year={1996},
  volume={3},
  number={1},
  pages={24-32},
  doi={10.1109/100.486658}
}
```

```bibtex
@inproceedings{pcorke_rtb_py,
  title={Not your grandmother’s toolbox--the Robotics Toolbox reinvented for Python},
  author={Corke, Peter and Haviland, Jesse},
  booktitle={2021 IEEE International Conference on Robotics and Automation (ICRA)},
  pages={11357--11363},
  year={2021},
  organization={IEEE}
}
```
