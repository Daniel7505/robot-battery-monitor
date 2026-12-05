"""Where the stereo benchmark parks the robot. Poses only: NO target geometry here.

The benchmark supervisor (webots/controllers/stereo_benchmark) imports this to
teleport the robot. The surfaces' true positions live in src/stereo_bench_truth.py,
which only the grading script reads, so the robot side never sees an answer.

Every pose is derived from the planned lens-to-surface distance ``d`` along the
heading. Positions come from the shipped warehouse world (butlerbot_warehouse_obstacles.wbt);
nothing in the world is changed.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

LENS_X_M = 0.14  # stereo lenses sit this far ahead of the robot origin (ButlerBot.proto / stereo_depth.STEREO_X_M)
DISTANCES_M = (0.5, 1.0, 2.0, 3.0, 4.0)


@dataclass(frozen=True)
class BenchPose:
    surface: str
    d_m: float      # planned lens-to-surface distance along the heading
    x: float        # robot origin, world
    y: float
    yaw: float      # rad, about +z

    @property
    def pose_id(self) -> str:
        return f"{self.surface}_{self.d_m:g}m"


def _pose(surface: str, d: float, lens_xy: tuple[float, float], heading: tuple[float, float]) -> BenchPose:
    hx, hy = heading
    n = math.hypot(hx, hy)
    hx, hy = hx / n, hy / n
    return BenchPose(surface, d, lens_xy[0] - LENS_X_M * hx, lens_xy[1] - LENS_X_M * hy, math.atan2(hy, hx))


def bench_poses() -> list[BenchPose]:
    out: list[BenchPose] = []
    s2 = math.sqrt(0.5)
    for d in DISTANCES_M:
        # plain wall: right wall inner face y = -17.0, mid cross-aisle x = 38.25 (racks end at 36.2 / 40.3)
        out.append(_pose("plain_wall", d, (38.25, -17.0 + d), (0.0, -1.0)))
    for d in DISTANCES_M:
        if d < 1.0:
            continue  # at 0.5 m the robot body (half width 0.44 m) would sit inside the two walls
        # corner: apex (-4, -17) where the dock wall meets the right wall, robot on the diagonal facing it
        out.append(_pose("corner", d, (-4.0 + d * s2, -17.0 + d * s2), (-1.0, -1.0)))
    for d in DISTANCES_M:
        # closed roll-up door RCV-4 (y = -9, face x = -4.16), facing the dock wall
        out.append(_pose("doorway", d, (-4.16 + d, -9.0), (-1.0, 0.0)))
    for d in DISTANCES_M:
        # speckle-textured box in aisle 5 (front face x = 27.825), approached along y = 18
        out.append(_pose("obj_box", d, (27.825 - d, 18.0), (1.0, 0.0)))
    for d in DISTANCES_M:
        # waist-height table (front edge x = 4.3), approached along y = 6
        out.append(_pose("obj_table", d, (4.3 - d, 6.0), (1.0, 0.0)))
    return out
