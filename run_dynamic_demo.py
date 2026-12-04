"""Run sensor-driven stop/wait/resume around a moving crossing obstacle."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
import time
from datetime import datetime
from pathlib import Path

# Must precede importing MuJoCo's rendering modules.
if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "osmesa")
os.environ.setdefault("OMP_NUM_THREADS", "2")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "2")

import numpy as np

from dynamic_control import CrossingMotion, RangeWaitGuard, PersistentHitFilter, planar_base_clearance, remaining_route_distance

from navigation import follow_path, forward_obstacle_distance, wrap_angle
from robot import A1Robot, CONTROL_DT
from scene import BOUNDS, START, GOAL, cast_lidar, make_model
from slam import LidarSLAM

POLICY_SHA256 = "e886847fe266e3c2f7c08825fceeaecfa75c7eac5f780b25b6d4dca173ff8bef"


def resolve_assets(a1=None, policy=None):
    roots = [Path.home()/"Dog_demo/experiments/collaborative_semgauss/assets",
             Path(__file__).resolve().parent/"assets",
             Path(__file__).resolve().parent.parent/"Dog_demo/Dog_demo/experiments/collaborative_semgauss/assets",
             Path.home()/"StrideTogether/Dog_demo/experiments/collaborative_semgauss/assets"]
    if a1 is None:
        a1 = os.environ.get("A1_XML")
    if policy is None:
        policy = os.environ.get("A1_POLICY")
    if a1 is None:
        a1 = next((root/relative for root in roots
                   for relative in ("menagerie/unitree_a1/a1.xml", "mujoco_menagerie/unitree_a1/a1.xml")
                   if (root/relative).is_file()), None)
    if policy is None:
        relative = "SimEnv/src/unitree_guide/logs/policy_act_inference_plane.pt"
        policy = next((root/relative for root in roots if (root/relative).is_file()), None)
    if a1 is None or policy is None:
        raise FileNotFoundError("Assets not found. Set A1_XML and A1_POLICY, or pass --a1 and --policy. See README.")
    a1, policy = Path(a1).expanduser().resolve(), Path(policy).expanduser().resolve()
    if not a1.is_file() or not (a1.parent/"assets").is_dir():
        raise FileNotFoundError(f"A1 XML or its sibling assets directory is missing: {a1}")
    if not policy.is_file():
        raise FileNotFoundError(f"Policy is missing: {policy}")
    digest = hashlib.sha256(policy.read_bytes()).hexdigest()
    if digest != POLICY_SHA256:
        raise ValueError(f"Unsupported policy SHA256: {digest}. Use the documented SimEnv checkpoint.")
    return a1, policy


def event(phase, robot, slam, **details):
    record = dict(phase=phase, sim_time_s=round(float(robot.data.time), 3),
                  estimated_xy=slam.pose[:2].tolist(), **details)
    print(json.dumps(record, ensure_ascii=False), flush=True)
    return record


def body_twist(robot):
    """Average of physics-rate odometry increments, not a post-step twist sample."""
    return robot.last_local_delta/CONTROL_DT, robot.last_yaw_delta/CONTROL_DT


def run(args):
    a1, policy = resolve_assets(args.a1, args.policy)
    output = args.output.expanduser().resolve()
    if output.exists() and any(output.iterdir()):
        raise FileExistsError(f"Output directory is not empty: {output}. Choose a new --output.")
    output.mkdir(parents=True, exist_ok=True)
    motion = CrossingMotion(start_y=1.4 if args.direction == "left-to-right" else -1.4,
                            speed=args.crossing_speed, start_time=args.crossing_start,
                            hold_seconds=args.crossing_hold)
    motion_config = None if args.empty else motion.config()
    guard = RangeWaitGuard()
    persistence = PersistentHitFilter()
    minimum_clearance = float("inf")
    maximum_wait_drift = 0.
    wait_reference = None
    config = dict(demo_type="dynamic_crossing", dynamic_obstacle=motion_config,
                  direction=args.direction, guard=dict(stop_range_m=guard.stop_range,
                  release_range_m=guard.release_range, half_width_m=guard.half_width,
                  clear_seconds=guard.clear_seconds, minimum_stop_range_m=guard.minimum_stop_range,
                  body_margin_m=guard.body_margin, remaining_route_horizon=True),
                  a1=str(a1), policy=str(policy), start=list(START), goal=list(GOAL),
                  obstacle_y=0., obstacle_half_width=.48, no_obstacle=True, bounds=list(BOUNDS),
                  clearance=args.clearance, resolution=.08, seed=args.seed,
                  max_seconds=args.max_seconds, goal_tolerance_m=.20, implementation_version=2)
    (output/"config.json").write_text(json.dumps(config, indent=2), encoding="utf-8")
    model = make_model(a1, no_obstacle=True, moving_obstacle=motion_config)
    mocap_id = int(model.body_mocapid[model.body("crossing_body").id]) if not args.empty else None
    def move_obstacle(data, stamp):
        if mocap_id is not None:
            data.mocap_pos[mocap_id] = motion.position(stamp)
    robot = A1Robot(model, policy, START)
    slam = LidarSLAM(START, BOUNDS, clearance=args.clearance)
    rng = np.random.default_rng(args.seed)
    max_range = 6.
    path = np.asarray([START, START], dtype=float)
    events, frames, trace, plans = [], [], [], []
    plan_failures = []
    wait_since = None
    current_plan_mode = "navigate"
    path_index = 1
    plan_count = 0
    scan_next = plan_next = frame_next = 0.
    hold_time = 0.
    failure = None
    phase = "SETTLE"
    last_progress = 0.
    guard_steps = 0
    wall_started = time.monotonic()
    bearings = np.linspace(-np.pi, np.pi, 240, endpoint=False)
    distances = np.full(len(bearings), max_range)
    viewer = None
    if args.viewer:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(model, robot.data)
    events.append(event(phase, robot, slam))
    try:
        while robot.data.time < args.max_seconds:
            now = float(robot.data.time)
            if now >= scan_next-1e-8:
                # Simulator truth is used only inside the virtual sensor.
                bearings, distances = cast_lidar(model, robot.data, robot.yaw)
                stable_hits = persistence.update(now, slam.pose, bearings, distances, max_range)
                slam.update(bearings, distances, max_range, stable_hits)
                route_remaining = remaining_route_distance(path, slam.pose[:2], path_index, GOAL)
                transition, nearest = guard.update(now, bearings, distances, route_remaining)
                guard_diagnostic = dict(nearest_range_m=nearest, remaining_route_m=route_remaining,
                                        stop_range_m=guard.effective_stop_range,
                                        release_range_m=guard.effective_release_range)
                if transition == "WAIT_OBSTACLE":
                    phase = transition
                    wait_reference = robot.xy.copy()
                    events.append(event(phase, robot, slam, **guard_diagnostic))
                elif transition == "RESUME":
                    phase = "NAVIGATE"
                    plan_next = now
                    wait_since = None
                    events.append(event("RESUME", robot, slam, **guard_diagnostic))
                scan_next = now+.10
            if guard.waiting and wait_reference is not None:
                maximum_wait_drift = max(maximum_wait_drift, float(np.linalg.norm(robot.xy-wait_reference)))
            if not args.empty:
                minimum_clearance = min(minimum_clearance,
                                        planar_base_clearance(robot.xy,motion.position(now),motion))
            command = np.zeros(3)
            goal_distance = float(np.linalg.norm(slam.pose[:2]-GOAL))
            if now >= 1.2 and not guard.waiting:
                if phase == "SETTLE":
                    phase = "NAVIGATE"
                    events.append(event(phase, robot, slam))
                if goal_distance <= .20:
                    hold_time += CONTROL_DT
                    phase = "GOAL_HOLD"
                    if hold_time >= .6:
                        phase = "DONE"
                        events.append(event(phase, robot, slam))
                        break
                else:
                    hold_time = 0.
                    if now >= plan_next-1e-8:
                        plan = slam.map.plan(slam.pose[:2], np.asarray(GOAL))
                        plan_count += 1
                        plan_next = now+.6
                        if plan is None:
                            path = np.asarray([slam.pose[:2], slam.pose[:2]])
                            diagnostic = dict(slam.map.last_failure or {"reason": "unspecified"})
                            plan_failures.append(dict(time_s=now, pose=slam.pose.tolist(), **diagnostic))
                            if wait_since is None:
                                wait_since = now
                            if phase != "WAIT_FOR_PLAN":
                                phase = "WAIT_FOR_PLAN"
                                events.append(event(phase, robot, slam, plan_diagnostic=diagnostic))
                            if now-wait_since >= 10.:
                                raise RuntimeError("No feasible plan for 10 simulation seconds: "+
                                                   json.dumps(diagnostic, ensure_ascii=False))
                        else:
                            wait_since = None
                            path = plan.points
                            path_index = 1
                            current_plan_mode = plan.mode
                            new_phase = "RECOVER_CLEARANCE" if plan.mode == "recover_clearance" else "NAVIGATE"
                            if phase != new_phase:
                                phase = new_phase
                                events.append(event(phase, robot, slam))
                            plans.append(dict(time_s=now, xy=path.tolist(),
                                              length_m=plan.length_m, mode=plan.mode,
                                              unknown_fraction=plan.unknown_fraction))
                    if phase in ("NAVIGATE", "RECOVER_CLEARANCE"):
                        speed = min(args.speed, .22) if current_plan_mode == "recover_clearance" else args.speed
                        command, path_index = follow_path(path, slam.pose[:2], slam.pose[2], speed, path_index)
                        # Direct range-based stop is independent of map/pose estimation.
                        if forward_obstacle_distance(bearings, distances) < .56:
                            command[0] = 0.
                            guard_steps += 1
            if now >= frame_next-1e-8:
                frames.append((now, robot.data.qpos.copy(), slam.pose.copy(), slam.map.labels(), path.copy(), robot.data.mocap_pos.copy(), phase))
                frame_next = now+.10
            if now-last_progress >= 2. or now == 0.:
                last_progress = now
                print(json.dumps(dict(phase=phase, sim_time_s=round(now, 2),
                                      estimated_goal_error_m=round(goal_distance, 3),
                                      scans=slam.map.scan_count, plans=plan_count,
                                      plan_failure=slam.map.last_failure,
                                      elapsed_wall_s=round(time.monotonic()-wall_started, 1))), flush=True)
            trace.append([now, *robot.xy, robot.yaw, *slam.pose, *slam.odometry, *command])
            robot.advance(command, step_hook=move_obstacle)
            measured_v, measured_w = body_twist(robot)
            # Virtual odometry: physics-rate velocity integration and IMU increments, with bias/noise.
            measured_v = measured_v*np.array([1.015, .99])+rng.normal(0., .004, 2)
            measured_w = measured_w*1.008+.0007+float(rng.normal(0., .001))
            slam.predict(measured_v*CONTROL_DT, measured_w*CONTROL_DT)
            if robot.contact_steps:
                raise RuntimeError("Robot contacted an obstacle or wall.")
            if viewer is not None:
                if not viewer.is_running():
                    raise KeyboardInterrupt
                viewer.sync()
        if phase != "DONE":
            raise RuntimeError(f"Task timed out after {args.max_seconds}s of simulation.")
    except KeyboardInterrupt:
        failure = "Interrupted by user."
        phase = "INTERRUPTED"
    except Exception as exc:
        failure = str(exc)
        phase = "FAILED"
        print(f"FAILED: {exc}", flush=True)
    finally:
        if viewer is not None:
            viewer.close()
        frames.append((float(robot.data.time), robot.data.qpos.copy(), slam.pose.copy(),
                       slam.map.labels(), path.copy(), robot.data.mocap_pos.copy(), phase))
        actual_goal_error = float(np.linalg.norm(robot.xy-GOAL))
        if phase == "DONE" and actual_goal_error > .25:
            failure = "Estimated arrival did not pass independent ground-truth goal evaluation."
            phase = "FAILED"
        if phase == "DONE" and not args.empty and (guard.wait_count == 0 or guard.resume_count == 0):
            failure = "Goal reached without an observed wait/resume interaction; scenario not validated."
            phase = "FAILED"
        actual = np.asarray(trace, dtype=float)
        if len(actual):
            slam_error = np.linalg.norm(actual[:, 1:3]-actual[:, 4:6], axis=1)
            odom_error = np.linalg.norm(actual[:, 1:3]-actual[:, 7:9], axis=1)
            traveled = float(np.linalg.norm(np.diff(actual[:, 1:3], axis=0), axis=1).sum())
            position_rmse = float(np.sqrt(np.mean(slam_error**2)))
            odometry_rmse = float(np.sqrt(np.mean(odom_error**2)))
        else:
            traveled = position_rmse = odometry_rmse = 0.
        max_points = max(len(f[4]) for f in frames)
        path_frames = np.full((len(frames), max_points, 2), np.nan, dtype=np.float32)
        for i, frame in enumerate(frames):
            path_frames[i, :len(frame[4])] = frame[4]
        np.savez_compressed(output/"replay.npz", time=[f[0] for f in frames],
                            qpos=[f[1] for f in frames], pose=[f[2] for f in frames],
                            grid=[f[3] for f in frames], path=path_frames,
                            origin=slam.map.origin, resolution=slam.map.resolution,
                            mocap_pos=[f[5] for f in frames], phase=[f[6] for f in frames])
        np.savez_compressed(output/"map.npz", evidence=slam.map.evidence,
                            observed=slam.map.observed, origin=slam.map.origin,
                            resolution=slam.map.resolution)
        header = "time,true_x,true_y,true_yaw,slam_x,slam_y,slam_yaw,odom_x,odom_y,odom_yaw,cmd_vx,cmd_vy,cmd_yaw"
        np.savetxt(output/"trace.csv", actual.reshape(-1, 13), delimiter=",", header=header, comments="")
        report = dict(demo_type="dynamic_crossing", implementation_version=2,
                      wait_events=guard.wait_count, resume_events=guard.resume_count,
                      wait_seconds=guard.wait_seconds(float(robot.data.time)),
                      wait_intervals=guard.intervals, maximum_wait_drift_m=maximum_wait_drift,
                      minimum_planar_base_clearance_proxy_m=None if args.empty else minimum_clearance,
                      dynamic_interaction_observed=bool(guard.wait_count and guard.resume_count),
                      controller_inputs="Lidar ranges/bearings, noisy relative odometry, initial pose and goal only",
                      mapping="Persistent range endpoints + free-space ray clearing; no object truth labels",
                      obstacle_motion="Scripted kinematic mocap box; not a simulated human",
                      success=phase == "DONE" and failure is None and robot.contact_steps == 0,
                      phase=phase, failure=failure, sim_seconds=round(float(robot.data.time), 2),
                      wall_seconds=round(time.monotonic()-wall_started, 2),
                      goal_error_m=actual_goal_error, estimated_goal_error_m=float(np.linalg.norm(slam.pose[:2]-GOAL)),
                      traveled_m=traveled, robot_environment_contact_steps=robot.contact_steps,
                      robot_environment_collision_events=robot.contact_episodes.events,
                      clearance_recovery_events=sum(e.get("phase") == "RECOVER_CLEARANCE" for e in events),
                      contacted_geoms=sorted(robot.contact_names), scans=slam.map.scan_count,
                      map_observed_cells=int(slam.map.observed.sum()),
                      planning_attempts=plan_count, successful_plans=len(plans),
                      local_stop_control_steps=guard_steps, scan_matches=slam.match_count,
                      corrected_scans=slam.corrected_scans, slam_position_rmse_m=position_rmse,
                      odometry_position_rmse_m=odometry_rmse,
                      slam_position_p95_m=float(np.percentile(slam_error, 95)) if len(actual) else 0.,
                      slam_position_max_m=float(slam_error.max()) if len(actual) else 0.,
                      last_plan_failure=slam.map.last_failure,
                      odometry_sensor="Physics-rate free-joint velocity integration + virtual IMU attitude increments, with bias/noise",
                      localization="Noisy body-velocity odometry + local 2D lidar scan matching; no loop closure",
                      planning="Online occupancy + inflated A*; unknown cells allowed with penalty and local range guard",
                      ground_truth_usage="Virtual sensor generation and offline evaluation only; initial pose is known",
                      events=events)
        (output/"mission.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        (output/"plan_failures.json").write_text(json.dumps(plan_failures, indent=2), encoding="utf-8")
        (output/"plans.json").write_text(json.dumps(plans, indent=2), encoding="utf-8")
        print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
        print(f"Output: {output}", flush=True)
    return 0 if report["success"] else (130 if phase == "INTERRUPTED" else 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--a1", type=Path)
    parser.add_argument("--policy", type=Path)
    parser.add_argument("--output", type=Path,
                        default=Path("outputs")/datetime.now().strftime("dynamic_crossing_%Y%m%d_%H%M%S"))
    parser.add_argument("--direction", choices=("left-to-right","right-to-left"), default="left-to-right")
    parser.add_argument("--crossing-speed", type=float, default=.30)
    parser.add_argument("--crossing-start", type=float, default=8.)
    parser.add_argument("--crossing-hold", type=float, default=8.)
    parser.add_argument("--empty", action="store_true", help="No moving obstacle: negative control.")
    parser.add_argument("--speed", type=float, default=.26)
    parser.add_argument("--clearance", type=float, default=.60)
    parser.add_argument("--max-seconds", type=float, default=120.)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--viewer", action="store_true", help="Optional live window; requires GLFW rather than OSMesa.")
    args = parser.parse_args()
    if not (0.05 <= args.speed <= .35 and .45 <= args.clearance <= .8):
        parser.error("Use speed 0.05..0.35 m/s and clearance 0.45..0.8 m.")
    if not (.15 <= args.crossing_speed <= .50 and 0 <= args.crossing_start <= 60 and
            0 <= args.crossing_hold <= 30):
        parser.error("Use crossing speed 0.15..0.50 m/s, start 0..60 s and hold 0..30 s.")
    if not 5 <= args.max_seconds <= 600:
        parser.error("--max-seconds must be between 5 and 600 simulation seconds.")
    try:
        return run(args)
    except (FileNotFoundError, FileExistsError, ValueError, ImportError) as exc:
        print(f"Setup error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
