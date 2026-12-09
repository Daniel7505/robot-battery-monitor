"""Ground truth + grading for the stereo benchmark. Used ONLY by scripts/stereo_benchmark.py grade.

Never imported by the controller, mapper, driver or brain (no-oracle rule). Surfaces are axis-aligned
rectangles ("patches") of the shipped warehouse world; ``check_against_world`` re-reads their node
translations from the .wbt so a changed world cannot silently invalidate the truth.

Convention: bot frame = x forward from the axle, y left, z up (same as src/stereo_depth.py).
Distances reported lens-relative (bot x minus the left lens x).
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class Patch:
    axis: str            # plane normal axis: 'x' | 'y' | 'z'
    value: float         # plane position along that axis (world, m)
    a: tuple[float, float]  # extent along the first other axis (x,y,z order)
    b: tuple[float, float]  # extent along the second other axis


# --- surfaces (world m). Source node in the comment; sizes from webots/worlds/butlerbot_warehouse_obstacles.wbt
WALL_RIGHT_Y = -17.0   # wall_right: y -17.15, 0.3 thick -> inner face -17.0
DOCK_X = -4.0          # wall_dock_*: x -4.15, 0.3 thick -> inner face -4.0
DOOR_X = -4.16         # door_rcv4: x -4.2, 0.08 thick -> face -4.16, y -10.5..-7.5, z 0..3.2
SURFACES: dict[str, list[Patch]] = {
    "plain_wall": [Patch("y", WALL_RIGHT_Y, (-4.0, 61.0), (0.0, 9.0))],
    "corner": [Patch("y", WALL_RIGHT_Y, (-4.0, 61.0), (0.0, 9.0)),
               Patch("x", DOCK_X, (-17.0, -10.5), (0.0, 9.0))],
    "doorway": [Patch("x", DOOR_X, (-10.5, -7.5), (0.0, 3.2)),
                Patch("x", DOCK_X, (-10.5, -7.5), (3.2, 9.0)),
                Patch("x", DOCK_X, (-17.0, -10.5), (0.0, 9.0)),
                Patch("x", DOCK_X, (-7.5, -6.0), (0.0, 9.0))],
    "obj_box": [Patch("x", 27.825, (17.75, 18.25), (0.0, 0.5)),   # obs_box 0.6 x 0.5 x 0.5 at (28.125, 18)
                Patch("z", 0.5, (27.825, 28.425), (17.75, 18.25))],
    "obj_table": [Patch("x", 4.3, (4.8, 7.2), (0.85, 0.9)),        # obs_table top 0.9 x 2.4 x 0.05, z 0.85..0.9
                  Patch("z", 0.85, (4.3, 5.2), (4.8, 7.2))],        # its underside (camera is below the slab)
}
# node name -> (world translation it must have)
WORLD_CHECKS = {
    "wall_right": (28.5, -17.15, 4.5), "wall_dock_1": (-4.15, -13.75, 4.5), "door_rcv4": (-4.2, -9.0, 1.6),
    "obs_box": (28.125, 18.0, 0.25), "obs_table": (4.75, 6.0, 0.45),
}


def check_against_world(wbt: str | Path) -> list[str]:
    """Problems found re-reading the world (empty = truth matches the shipped world)."""
    txt = Path(wbt).read_text(encoding="utf-8")
    problems = []
    for name, want in WORLD_CHECKS.items():
        m = re.search(r'translation ([-\d.e]+) ([-\d.e]+) ([-\d.e]+)\s*\n\s*(?:rotation[^\n]*\n\s*)?name "%s"' % re.escape(name), txt)
        if not m:
            problems.append(f"{name}: not found in {Path(wbt).name}")
            continue
        got = tuple(float(v) for v in m.groups())
        if max(abs(g - w) for g, w in zip(got, want)) > 1e-6:
            problems.append(f"{name}: world has {got}, truth assumes {want}")
    return problems


def _rot_cam(rotation) -> np.ndarray:
    x, y, z, a = (float(v) for v in rotation)
    n = math.sqrt(x * x + y * y + z * z) or 1.0
    x, y, z = x / n, y / n, z / n
    c, s, C = math.cos(a), math.sin(a), 1 - math.cos(a)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def true_pixel_hits(surface: str, robot_pos, robot_R, cam: dict, cols: np.ndarray, rows: np.ndarray):
    """Per pixel: (hit mask, true bot-frame x of the hit). Independent of the stereo pipeline:
    rays come from the live left-camera pose + the Webots pinhole model, intersected with the patches."""
    Rw = np.asarray(robot_R, dtype=np.float64).reshape(3, 3)
    P = np.asarray(robot_pos, dtype=np.float64)
    Rc = _rot_cam(cam["rotation"])
    w, h, fov = cam["width"], cam["height"], cam["fov"]
    f = (w / 2.0) / math.tan(fov / 2.0)
    cx, cy = (w - 1) / 2.0, (h - 1) / 2.0
    d_cam = np.stack([np.full(cols.shape, f), cx - cols.astype(float), cy - rows.astype(float)], axis=-1)
    D = (Rw @ Rc @ d_cam.T).T
    O = P + Rw @ np.asarray(cam["translation"], dtype=np.float64)
    best_t = np.full(cols.shape, np.inf)
    ax_i = {"x": 0, "y": 1, "z": 2}
    for p in SURFACES[surface]:
        i = ax_i[p.axis]
        oa = [k for k in range(3) if k != i]
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (p.value - O[i]) / D[:, i]
        H = O[None, :] + t[:, None] * D
        ok = (t > 0) & (H[:, oa[0]] >= p.a[0]) & (H[:, oa[0]] <= p.a[1]) & (H[:, oa[1]] >= p.b[0]) & (H[:, oa[1]] <= p.b[1])
        best_t = np.where(ok & (t < best_t), t, best_t)
    hit = np.isfinite(best_t)
    Hw = O[None, :] + np.where(hit, best_t, 0.0)[:, None] * D
    bot = (Hw - P[None, :]) @ Rw  # = Rw^T (H - P)
    return hit, bot[:, 0]
