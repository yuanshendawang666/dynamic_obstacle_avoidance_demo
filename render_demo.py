"""Render a saved execution into an MP4 and a map image (no policy inference)."""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "osmesa")

import cv2
import mujoco
import numpy as np

from scene import make_model


def map_panel(grid, origin, resolution, path, true_xy, slam_xy, goal, stamp):
    colors = np.array([[52, 46, 39], [218, 225, 227], [70, 76, 86]], dtype=np.uint8)
    image = colors[grid].copy()
    height = grid.shape[0]

    def pixel(xy):
        c, r = np.rint((np.asarray(xy)-origin)/resolution).astype(int)
        return int(c), int(r)
    for series, color in ((path, (66, 170, 50)), (true_xy, (25, 145, 245)),
                           (slam_xy, (230, 150, 20))):
        series = np.asarray(series)
        series = series[np.isfinite(series).all(axis=1)]
        if len(series) >= 2:
            points = np.array([pixel(p) for p in series], dtype=np.int32)
            cv2.polylines(image, [points], False, color, 1, cv2.LINE_AA)
    cv2.circle(image, pixel(goal), 2, (50, 200, 75), -1)
    if len(slam_xy):
        cv2.circle(image, pixel(slam_xy[-1]), 2, (240, 120, 15), -1)
    image = cv2.flip(image, 0)
    width = 376
    map_height = round(width*height/grid.shape[1])
    panel = np.full((520, 400, 3), (35, 29, 23), dtype=np.uint8)
    cv2.putText(panel, "ONLINE LIDAR SLAM", (15, 30), cv2.FONT_HERSHEY_SIMPLEX, .66, (235, 238, 240), 1, cv2.LINE_AA)
    panel[50:50+map_height, 12:12+width] = cv2.resize(image, (width, map_height), interpolation=cv2.INTER_NEAREST)
    lines = [(f"Simulation: {stamp:.1f} s", (225, 230, 235)),
             ("Green: current A* route", (66, 190, 65)),
             ("Orange: actual trajectory (evaluation)", (25, 145, 245)),
             ("Blue: SLAM estimated trajectory", (230, 150, 20)),
             ("Dark cells: unknown / unobserved", (180, 180, 180)),
             ("Unknown cells have a planning penalty.", (180, 180, 180)),
             ("Live range guard can stop forward motion.", (180, 180, 180))]
    y = 50+map_height+29
    for line, color in lines:
        cv2.putText(panel, line, (13, y), cv2.FONT_HERSHEY_SIMPLEX, .39, color, 1, cv2.LINE_AA)
        y += 23
    return panel


def render(args):
    run = args.execution.expanduser().resolve()
    config = json.loads((run/"config.json").read_text(encoding="utf-8"))
    report = json.loads((run/"mission.json").read_text(encoding="utf-8"))
    replay = np.load(run/"replay.npz", allow_pickle=False)
    asset = args.a1 or Path(config["a1"])
    model = make_model(asset, config["obstacle_y"], config["obstacle_half_width"], config["no_obstacle"],
                       moving_obstacle=config.get("dynamic_obstacle"))
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(camera)
    camera.lookat[:] = [0., 0., .15]
    camera.distance, camera.azimuth, camera.elevation = 7.8, 90., -62.
    options = mujoco.MjvOption()
    options.geomgroup[:] = 1
    output = run/"avoidance.mp4"
    writer = cv2.VideoWriter(str(output), cv2.VideoWriter_fourcc(*"mp4v"), args.fps, (1200, 520))
    if not writer.isOpened():
        raise RuntimeError("Cannot create MP4. Check OpenCV video support and output permissions.")
    renderer = None
    started = time.monotonic()
    stamps = np.arange(0., float(replay["time"][-1])+1./args.fps, 1./args.fps)
    try:
        renderer = mujoco.Renderer(model, height=520, width=800)
        for frame_no, stamp in enumerate(stamps):
            index = min(len(replay["time"])-1, max(0, int(np.searchsorted(replay["time"], stamp, side="right"))-1))
            data.qpos[:] = replay["qpos"][index]
            if "mocap_pos" in replay.files:
                data.mocap_pos[:] = replay["mocap_pos"][index]
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera=camera, scene_option=options)
            outside = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
            panel = map_panel(replay["grid"][index], replay["origin"], float(replay["resolution"]),
                              replay["path"][index], replay["qpos"][:index+1, :2],
                              replay["pose"][:index+1, :2], config["goal"], stamp)
            frame = np.hstack((outside, panel))
            cv2.rectangle(frame, (0, 0), (800, 54), (35, 29, 23), -1)
            dynamic = config.get("demo_type") == "dynamic_crossing"
            text = ("StrideTogether | Dynamic crossing: STOP / WAIT / RESUME" if dynamic
                    else "StrideTogether | A1 + 2D lidar SLAM + A*")
            if dynamic and "phase" in replay.files:
                state = str(replay["phase"][index])
                color = (50,180,255) if state == "WAIT_OBSTACLE" else (80,220,120)
                cv2.putText(frame, state, (20,85), cv2.FONT_HERSHEY_SIMPLEX,.75,color,2,cv2.LINE_AA)
            cv2.putText(frame, text, (16, 24), cv2.FONT_HERSHEY_SIMPLEX, .62, (235, 238, 240), 1, cv2.LINE_AA)
            cv2.putText(frame, f"t = {stamp:.1f} s    CPU software rendering / simulated sensors",
                        (16, 45), cv2.FONT_HERSHEY_SIMPLEX, .43, (185, 200, 210), 1, cv2.LINE_AA)
            if frame_no == len(stamps)-1:
                status = "SUCCESS" if report["success"] else "FAILED: check mission.json"
                color = (60, 200, 100) if report["success"] else (60, 80, 240)
                cv2.putText(frame, status, (20, 493), cv2.FONT_HERSHEY_SIMPLEX, .85, color, 2, cv2.LINE_AA)
                cv2.imwrite(str(run/"overview.png"), frame)
                cv2.imwrite(str(run/"path_map.png"), panel)
                # Hold the outcome for one second without recomputing rendering.
                for _ in range(args.fps):
                    writer.write(frame)
            writer.write(frame)
            if frame_no % 40 == 0 or frame_no == len(stamps)-1:
                print(f"Rendered {frame_no+1}/{len(stamps)} frames", flush=True)
    finally:
        writer.release()
        if renderer is not None:
            renderer.close()
        replay.close()
    (run/"render.json").write_text(json.dumps(dict(fps=args.fps, width=1200, height=520,
                                                   render_seconds=round(time.monotonic()-started, 2)),
                                             indent=2), encoding="utf-8")
    print(f"Video: {output}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execution", required=True, type=Path)
    parser.add_argument("--a1", type=Path, help="Override the A1 XML path if execution files were copied from another machine.")
    parser.add_argument("--fps", type=int, default=8)
    args = parser.parse_args()
    if not 1 <= args.fps <= 30:
        parser.error("--fps must be 1..30.")
    render(args)


if __name__ == "__main__":
    main()
