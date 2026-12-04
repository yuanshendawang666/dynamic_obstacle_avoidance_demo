"""Check installed packages, A1/checkpoint compatibility, lidar, and rendering."""
from __future__ import annotations
import argparse
import json
from pathlib import Path

# Imports run_demo first to select OSMesa on Linux before importing MuJoCo.
from run_demo import resolve_assets
from robot import A1Robot, planar_increment, quaternion_yaw
from scene import START, cast_lidar, make_model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--a1", type=Path)
    parser.add_argument("--policy", type=Path)
    parser.add_argument("--skip-render", action="store_true")
    args = parser.parse_args()
    import cv2
    import mujoco
    import numpy as np
    import scipy
    import torch

    a1, policy = resolve_assets(args.a1, args.policy)
    model = make_model(a1)
    robot = A1Robot(model, policy, START)
    for _ in range(40):
        robot.advance(np.zeros(3))
    # Independent odometry consistency probe on an unobstructed short segment.
    # Absolute position is read for evaluation only, never fed to SLAM.
    reference_start = robot.xy.copy()
    integrated = np.zeros(2)
    for _ in range(100):
        heading = quaternion_yaw(robot.data.qpos[3:7])
        robot.advance(np.array([.22, 0., 0.]))
        midpoint = heading+.5*robot.last_yaw_delta
        c, sn = np.cos(midpoint), np.sin(midpoint)
        integrated += np.array([[c, -sn], [sn, c]]) @ robot.last_local_delta
    displacement = robot.xy-reference_start
    odometry_consistency_error = float(np.linalg.norm(integrated-displacement))
    if odometry_consistency_error > .03:
        raise RuntimeError(f"Odometry consistency failed: {odometry_consistency_error:.4f} m")
    if np.linalg.norm(displacement) < .05:
        raise RuntimeError("The short locomotion probe did not move the robot enough.")
    if robot.contact_steps:
        raise RuntimeError("The short locomotion probe contacted the environment.")
    for _ in range(20):
        robot.advance(np.zeros(3))
    bearings, ranges = cast_lidar(model, robot.data, robot.yaw)
    if not np.isfinite(ranges).all() or len(ranges) != 240 or ranges.min() < .4:
        raise RuntimeError("Unexpected lidar ranges; verify geometry groups and robot self-exclusion.")
    if not args.skip_render:
        with mujoco.Renderer(model, height=120, width=160) as renderer:
            renderer.update_scene(robot.data)
            frame = renderer.render()
            if frame.shape != (120, 160, 3):
                raise RuntimeError("Unexpected rendered frame shape.")
    print(json.dumps(dict(status="OK", mujoco=mujoco.__version__, torch=torch.__version__,
                          numpy=np.__version__, scipy=scipy.__version__, opencv=cv2.__version__,
                          a1=str(a1), policy=str(policy), checked_sim_seconds=float(robot.data.time),
                          odometry_consistency_error_m=odometry_consistency_error,
                          probe_displacement_m=float(np.linalg.norm(displacement)),
                          lidar_rays=len(bearings), minimum_range_m=float(ranges.min()),
                          rendering_checked=not args.skip_render), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
