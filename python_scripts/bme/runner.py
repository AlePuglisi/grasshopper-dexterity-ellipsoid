"""Command-line runner shared by the example scripts.

Each example calls :meth:`ExampleRunner.stage` once per analysed
configuration.  A stage prints the manipulability indices, draws a figure
with four views and then, depending on the command-line options, saves it
and/or shows it.  Shown figures block until their window is closed, which
plays the role of ``pause`` in the MATLAB scripts.
"""

from __future__ import annotations

import argparse
import re
from collections.abc import Sequence
from pathlib import Path

import matplotlib.pyplot as plt
import roboticstoolbox as rtb
from spatialmath import SE3

from .manipulability import StageResult, analyze_configuration
from .plotting import stage_figure


def example_parser(description: str) -> argparse.ArgumentParser:
    """Argument parser with the options common to every example."""
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--save-dir", type=Path, default=None,
                        help="save one PNG per stage in this folder")
    parser.add_argument("--no-show", action="store_true",
                        help="do not open figure windows (useful with --save-dir)")
    parser.add_argument("--views", default="3d,xy,xz,yz",
                        help="comma-separated views per figure, among 3d, xy, xz, yz "
                             "(default: %(default)s)")
    return parser


class ExampleRunner:
    """Analyse, plot, save and show the stages of an example."""

    def __init__(self, args: argparse.Namespace, workspace: Sequence[float],
                 base_scale: float = 1.0, limb_scale: float = 1.0,
                 frame_length: float = 0.08):
        self.save_dir: Path | None = args.save_dir
        self.show: bool = not args.no_show
        self.views = [v.strip() for v in args.views.split(",") if v.strip()]
        self.workspace = workspace
        self.base_scale = base_scale
        self.limb_scale = limb_scale
        self.frame_length = frame_length
        self.results: list[StageResult] = []
        if self.save_dir is not None:
            self.save_dir.mkdir(parents=True, exist_ok=True)

    def stage(self, label: str, robot: Sequence[rtb.DHRobot], q, T_base: SE3,
              Q_lim=None) -> StageResult:
        result = analyze_configuration(robot, q, T_base, Q_lim, label)
        self.results.append(result)
        fig = stage_figure(robot, q, T_base, result, self.workspace, self.views,
                           self.base_scale, self.limb_scale, self.frame_length)
        if self.save_dir is not None:
            slug = re.sub(r"[^A-Za-z0-9]+", "_", label).strip("_").lower()
            path = self.save_dir / f"{len(self.results):02d}_{slug}.png"
            fig.savefig(path, dpi=130)
            print(f"  saved {path}")
        if self.show:
            plt.show()
        plt.close(fig)
        return result
