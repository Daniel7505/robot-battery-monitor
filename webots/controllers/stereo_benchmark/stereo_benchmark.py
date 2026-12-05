"""Stereo distance benchmark: a Supervisor test script, NOT the robot's controller.

Teleports ButlerBot to the fixed poses in src/stereo_bench_poses.py, lets it settle, runs the existing
stereo pipeline (src/stereo_depth.StereoObstacleSensor, the same rig the obstacle controller builds)
and saves, per pose, the left/right images, the disparity map and the robot / camera poses.
It knows NO surface geometry and computes NO distance error: grading is scripts/stereo_benchmark.py grade.
No driving: the wheels are held at zero velocity. Output dir: RBM_BENCH_OUT.
"""
from __future__ import annotations

import json
import os
import sys
import time

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

import numpy as np  # noqa: E402
from controller import Supervisor  # noqa: E402

from src.lane_camera import camera_model_from_device  # noqa: E402
from src.stereo_bench_poses import bench_poses  # noqa: E402
from src.stereo_depth import (  # noqa: E402
    STEREO_DEFS, STEREO_LEFT_POSE, STEREO_NAMES, STEREO_RIGHT_POSE, StereoObstacleSensor, StereoRig, bgra_to_gray,
)

SETTLE_STEPS = 160     # x basicTimeStep (8 ms) = ~1.3 s of sim time to settle after each teleport
CAM_PERIOD_MS = 32


def main() -> int:
    robot = Supervisor()
    dt = int(robot.getBasicTimeStep())
    out = os.environ.get("RBM_BENCH_OUT") or os.path.join(_ROOT, "logs", "stereo_benchmark", time.strftime("run_%Y%m%d_%H%M%S"))
    os.makedirs(out, exist_ok=True)
    node = robot.getSelf()
    f_tr, f_rot = node.getField("translation"), node.getField("rotation")
    z0 = float(f_tr.getSFVec3f()[2])

    for name in ("left_wheel", "right_wheel"):  # hold still: no driving
        try:
            m = robot.getDevice(name)
            m.setPosition(float("inf"))
            m.setVelocity(0.0)
        except Exception as exc:
            print(f"BENCH note: motor {name}: {exc}")
    devs = {}
    for n in STEREO_NAMES:
        devs[n] = robot.getDevice(n)
        devs[n].enable(CAM_PERIOD_MS)
    models = {}
    for n, const in (("stereo_left", STEREO_LEFT_POSE), ("stereo_right", STEREO_RIGHT_POSE)):
        why: list[str] = []
        models[n], src = camera_model_from_device(robot, devs[n], n, def_name=STEREO_DEFS[n], fallback_pose=const, errors=why)
        print(f"BENCH cam {n} pose from {src} {why or ''}")
    rig = StereoRig(models["stereo_left"], models["stereo_right"])
    sensor = StereoObstacleSensor(rig)
    print("BENCH " + rig.describe() + f" backend={sensor.backend}")
    L = models["stereo_left"]
    meta = {"rig": rig.describe(), "backend": sensor.backend, "dt_ms": dt,
            "cam_left": {"translation": list(L.translation), "rotation": list(L.rotation), "width": L.width,
                         "height": L.height, "fov": L.fov_rad},
            "cam_right": {"translation": list(models["stereo_right"].translation),
                          "rotation": list(models["stereo_right"].rotation)}, "poses": []}

    for pose in bench_poses():
        f_tr.setSFVec3f([pose.x, pose.y, z0])
        f_rot.setSFRotation([0.0, 0.0, 1.0, pose.yaw])
        node.resetPhysics()
        mid = None
        for k in range(SETTLE_STEPS):
            if robot.step(dt) == -1:
                return 1
            if k == SETTLE_STEPS - 25:
                mid = list(node.getPosition())
        p = list(node.getPosition())
        R = [float(v) for v in node.getOrientation()]
        li, ri = devs["stereo_left"].getImage(), devs["stereo_right"].getImage()
        gl, gr = bgra_to_gray(li, L.width, L.height), bgra_to_gray(ri, L.width, L.height)
        rep = sensor.process_gray(gl, gr)
        drift = float(np.linalg.norm(np.array(p) - np.array(mid)))
        np.savez_compressed(os.path.join(out, f"{pose.pose_id}.npz"), left=gl, right=gr, disp=sensor.disp.astype(np.float32),
                            robot_pos=np.array(p), robot_R=np.array(R))
        meta["poses"].append({"id": pose.pose_id, "surface": pose.surface, "d_m": pose.d_m, "commanded": [pose.x, pose.y, pose.yaw],
                              "settle_drift_m": drift, "up_z": R[8], "detector": {
                                  "detected": bool(rep.detected), "distance_m": rep.distance_m, "band": getattr(rep, "band", None),
                                  "n_points": getattr(rep, "n_points", None), "ms": sensor.ms}})
        print(f"BENCH {pose.pose_id}: pos=({p[0]:.3f},{p[1]:.3f}) up_z={R[8]:.4f} drift={drift * 1000:.1f}mm "
              f"detector={'%.2f m' % rep.distance_m if rep.detected else 'none'} ({sensor.ms:.0f} ms)")
    with open(os.path.join(out, "meta.json"), "w", encoding="utf-8") as fh:
        json.dump(meta, fh, indent=1)
    print(f"BENCH done: {len(meta['poses'])} poses -> {out}")
    robot.simulationQuit(0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
