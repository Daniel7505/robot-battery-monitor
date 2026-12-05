"""Stereo-camera distance benchmark (no driving). Two steps:

  python scripts/stereo_benchmark.py run [--out DIR]     # PC: opens Webots fast-forward, teleports ButlerBot to fixed poses
                                                         # in the warehouse world, saves frames/disparity, Webots quits itself
  python scripts/stereo_benchmark.py grade RUN_DIR       # any machine with numpy+matplotlib: truth, CSV, chart, summary

The world is the shipped butlerbot_warehouse_obstacles.wbt with ONE text change in a gitignored sibling file:
the robot's controller name (butlerbot_controller -> stereo_benchmark). Geometry, protos, sensors untouched.
Ground truth (src/stereo_bench_truth.py) is used only by ``grade``; the Webots side never sees it.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

WORLD = ROOT / "webots" / "worlds" / "butlerbot_warehouse_obstacles.wbt"
SIBLING = ROOT / "webots" / "worlds" / "butlerbot_warehouse_obstacles.stereo-bench.wbt"
CENTER_COLS = (0.25, 0.75)  # "center region" = middle half of the image columns, all rows
BLIND_FRACTION = 0.20       # valid_fraction below this = blind
SURFACE_LABEL = {"plain_wall": "plain wall", "corner": "corner (90°, plain)", "doorway": "closed door (recessed)",
                 "obj_box": "textured box", "obj_table": "waist-high table"}


def find_webots() -> str:
    cands = []
    if os.environ.get("WEBOTS_HOME"):
        home = Path(os.environ["WEBOTS_HOME"])
        cands += [home / "msys64" / "mingw64" / "bin" / "webots.exe", home / "msys64" / "webots.exe"]
    cands += [Path(r"C:\Program Files\Webots\msys64\mingw64\bin\webots.exe")]
    for c in cands:
        if c.exists():
            return str(c)
    found = shutil.which("webots")
    if found:
        return found
    raise SystemExit("Webots not found (set WEBOTS_HOME)")


def cmd_run(a) -> int:
    txt = WORLD.read_text(encoding="utf-8")
    old = 'controller "butlerbot_controller"'
    if txt.count(old) != 1:
        raise SystemExit("expected exactly one butlerbot_controller line in the world")
    SIBLING.write_text(txt.replace(old, 'controller "stereo_benchmark"'), encoding="utf-8")
    out = Path(a.out or ROOT / "logs" / "stereo_benchmark" / time.strftime("run_%Y%m%d_%H%M%S")).resolve()
    out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, RBM_BENCH_OUT=str(out), RBM_OBSTACLES="1", WEBOTS_PROJECT_HOME=str(ROOT / "webots"))
    cmd = [find_webots(), "--mode=fast", "--batch", "--stdout", "--stderr", str(SIBLING)]
    print("launch:", " ".join(cmd), "\nout:", out, flush=True)
    log = open(out / "webots_stdout.txt", "w", encoding="utf-8")
    p = subprocess.Popen(cmd, cwd=str(ROOT / "webots"), env=env, stdout=log, stderr=subprocess.STDOUT)
    try:
        p.wait(timeout=a.timeout_s)
    except subprocess.TimeoutExpired:
        print(f"TIMEOUT after {a.timeout_s}s: Webots left running (check state before killing)")
        return 2
    print(f"Webots exited {p.returncode}; meta.json {'present' if (out / 'meta.json').exists() else 'MISSING'}")
    return 0 if (out / "meta.json").exists() else 1


def _stats(run: Path, meta: dict, pose: dict, wbt_cam: dict, robot_pos, robot_R, disp, rig, frames: Path, left):
    from src.stereo_bench_truth import true_pixel_hits
    from src.stereo_depth import points_from_disparity

    H, W = disp.shape
    c0, c1 = int(W * CENTER_COLS[0]), int(W * CENTER_COLS[1])
    rr, cc = np.mgrid[0:H, c0:c1]
    rows, cols = rr.ravel(), cc.ravel()
    hit, tx = true_pixel_hits(pose["surface"], robot_pos, robot_R, wbt_cam, cols, rows)
    pts, prow, pcol = points_from_disparity(disp, rig, 8.0)
    mx = np.full(disp.shape, np.nan)
    mx[prow, pcol] = pts[:, 0]
    meas = mx[rows, cols]
    lens_x = rig.origin[0]
    tgt = hit
    valid = tgt & np.isfinite(meas)
    err = meas[valid] - tx[valid]
    res = dict(n_target_px=int(tgt.sum()), n_valid_px=int(valid.sum()),
               valid_fraction=float(valid.sum() / tgt.sum()) if tgt.sum() else float("nan"))
    if valid.sum():
        res.update(measured_m=float(np.median(meas[valid]) - lens_x), true_region_m=float(np.median(tx[valid]) - lens_x),
                   error_m=float(np.median(err)), p90_abs_err_m=float(np.percentile(np.abs(err), 90)))
    else:
        res.update(measured_m=float("nan"), true_region_m=float(np.median(tx[tgt]) - lens_x) if tgt.sum() else float("nan"),
                   error_m=float("nan"), p90_abs_err_m=float("nan"))
    # frame: left image with the true target pixels tinted + depth map (Z along optical axis)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    tmask = np.zeros(disp.shape, bool)
    tmask[rows[tgt], cols[tgt]] = True
    rgb = np.stack([left] * 3, -1).astype(np.float32) / 255.0
    rgb[tmask] = rgb[tmask] * 0.6 + np.array([0.4, 0.0, 0.0])
    rgb[:, [c0, c1 - 1]] = [1, 1, 0]
    Z = np.where(np.isfinite(disp) & (disp > 0), rig.fB / np.where(disp > 0, disp, 1), np.nan)
    cm = plt.get_cmap("turbo").copy()
    cm.set_bad("black")
    zc = cm(np.clip(np.nan_to_num(Z, nan=0.0) / 6.0, 0, 1))
    zc[~np.isfinite(Z)] = [0, 0, 0, 1]
    zc[..., :3][tmask & ~np.isfinite(Z)] = [0.25, 0.0, 0.0]
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.6))
    ax[0].imshow(rgb)
    ax[0].set_title(f"left image — red = true target pixels, yellow = centre region", fontsize=7)
    ax[1].imshow(zc[..., :3])
    ax[1].set_title("stereo depth Z (turbo 0–6 m, black = no match, dark red = target pixel with no match)", fontsize=7)
    for x in ax:
        x.axis("off")
    ttl = (f"{pose['id']}: valid {res['valid_fraction'] * 100:.0f}% of {res['n_target_px']} target px"
           + (f", error {res['error_m'] * 100:+.0f} cm" if res['n_valid_px'] else ", no valid depth"))
    fig.suptitle(ttl, fontsize=9)
    fig.tight_layout()
    fig.savefig(frames / f"{pose['id']}.png", dpi=110)
    plt.close(fig)
    return res


def cmd_grade(a) -> int:
    from src.lane_camera import CameraModel
    from src.stereo_bench_truth import SURFACES, check_against_world
    from src.stereo_depth import StereoRig

    run = Path(a.run).resolve()
    meta = json.loads((run / "meta.json").read_text(encoding="utf-8"))
    problems = check_against_world(WORLD)
    if problems:
        raise SystemExit("truth does not match the world: " + "; ".join(problems))
    cl, cr = meta["cam_left"], meta["cam_right"]
    rig = StereoRig(CameraModel("stereo_left", cl["translation"], cl["rotation"], cl["width"], cl["height"], cl["fov"]),
                    CameraModel("stereo_right", cr["translation"], cr["rotation"], cl["width"], cl["height"], cl["fov"]))
    frames = run / "frames"
    frames.mkdir(exist_ok=True)
    rows = []
    for pose in meta["poses"]:
        z = np.load(run / f"{pose['id']}.npz")
        r = _stats(run, meta, pose, cl, z["robot_pos"], z["robot_R"], z["disp"], rig, frames, z["left"])
        rows.append(dict(surface=pose["surface"], true_m=pose["d_m"], measured_m=r["measured_m"], error_m=r["error_m"],
                         valid_fraction=r["valid_fraction"], true_region_m=r["true_region_m"], p90_abs_err_m=r["p90_abs_err_m"],
                         n_target_px=r["n_target_px"], n_valid_px=r["n_valid_px"],
                         detector_m=pose["detector"]["distance_m"] if pose["detector"]["detected"] else "",
                         settle_drift_m=pose["settle_drift_m"], up_z=pose["up_z"]))
    fields = list(rows[0])
    with open(run / "results.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader()
        for r in rows:
            w.writerow({k: (f"{v:.4f}" if isinstance(v, float) and v == v else ("" if isinstance(v, float) else v)) for k, v in r.items()})
    _chart(run, rows)
    _summary(run, rows, meta)
    print(f"graded {len(rows)} poses -> {run} (results.csv, error_vs_distance.png, summary.md, frames/)")
    return 0


def _chart(run: Path, rows):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.6))
    for s in SURFACE_LABEL:
        rs = [r for r in rows if r["surface"] == s]
        if not rs:
            continue
        d = [r["true_m"] for r in rs]
        ax[0].plot(d, [r["error_m"] * 100 for r in rs], "o-", label=SURFACE_LABEL[s])
        ax[1].plot(d, [r["valid_fraction"] * 100 for r in rs], "o-", label=SURFACE_LABEL[s])
    ax[0].axhspan(-60, -30, color="red", alpha=0.10, label="Dan's hunch: reads 1–2 ft too close")
    ax[0].axhline(0, color="k", lw=0.8)
    ax[0].set(xlabel="true distance, lens to surface (m)", ylabel="median depth error (cm)  [negative = reads too close]",
              title="Stereo depth error vs distance (centre region)")
    ax[1].axhline(BLIND_FRACTION * 100, color="gray", ls="--", lw=0.8)
    ax[1].set(xlabel="true distance (m)", ylabel="% of target pixels with a valid depth", ylim=(-3, 103),
              title="Fill: how much of the surface the stereo can see")
    for x in ax:
        x.grid(alpha=0.3)
    ax[0].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(run / "error_vs_distance.png", dpi=120)
    plt.close(fig)


def _summary(run: Path, rows, meta):
    L = ["# Stereo distance benchmark", "", f"Rig: {meta['rig']}  (backend {meta['backend']})", ""]
    L += ["| surface | " + " | ".join(f"{d:g} m" for d in (0.5, 1, 2, 3, 4)) + " | mean bias | worst case |", "|---|" + "---|" * 7]
    for s in SURFACE_LABEL:
        rs = {r["true_m"]: r for r in rows if r["surface"] == s}
        if not rs:
            continue
        cells = []
        for d in (0.5, 1.0, 2.0, 3.0, 4.0):
            r = rs.get(d)
            if r is None:
                cells.append("–")
            elif r["n_valid_px"] == 0:
                cells.append(f"blind (0% of {r['n_target_px']} px)")
            else:
                cells.append(f"{r['error_m'] * 100:+.0f} cm @ {r['valid_fraction'] * 100:.0f}%")
        e = [r["error_m"] for r in rs.values() if r["error_m"] == r["error_m"]]
        worst = max(e, key=abs) if e else float("nan")
        L.append(f"| {SURFACE_LABEL[s]} | " + " | ".join(cells) + f" | {np.mean(e) * 100:+.0f} cm | {worst * 100:+.0f} cm |" if e else
                 f"| {SURFACE_LABEL[s]} | " + " | ".join(cells) + " | – | – |")
    L += ["", "cell = median error (measured − true, same pixels) @ share of target pixels that got a depth.", ""]
    close = [r for r in rows if r["error_m"] == r["error_m"] and -0.6 <= r["error_m"] <= -0.3]
    L.append(f"Hunch (reads 0.3–0.6 m too close): {len(close)} of {sum(1 for r in rows if r['error_m'] == r['error_m'])} graded poses "
             + ("— " + ", ".join(f"{r['surface']}@{r['true_m']:g}m" for r in close) if close else "") + ".")
    blind = [r for r in rows if r["valid_fraction"] < BLIND_FRACTION or r["n_valid_px"] == 0]
    L.append("Blind (<20% valid): " + (", ".join(f"{r['surface']}@{r['true_m']:g}m" for r in blind) if blind else "none") + ".")
    odd = [r for r in rows if r["up_z"] < 0.99 or r["settle_drift_m"] > 0.005]
    L.append("Poses where the robot was tilted or still moving: " + (", ".join(f"{r['surface']}@{r['true_m']:g}m (up_z {r['up_z']:.3f}, drift {r['settle_drift_m'] * 1000:.0f} mm)" for r in odd) if odd else "none") + ".")
    L.append("Textured wall: skipped, the shipped world has no textured wall (only the speckled obstacle props).")
    (run / "summary.md").write_text("\n".join(L) + "\n", encoding="utf-8")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--out")
    r.add_argument("--timeout-s", type=int, default=900)
    g = sub.add_parser("grade")
    g.add_argument("run")
    a = ap.parse_args(argv)
    return cmd_run(a) if a.cmd == "run" else cmd_grade(a)


if __name__ == "__main__":
    raise SystemExit(main())
