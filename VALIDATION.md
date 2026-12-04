# Validation record

## Checked locally

- Python syntax compilation for every Python module.
- run_demo.py --help and check_env.py --help.
- Sixteen unittest cases covering obstacle inflation, sensor-only mapping, conservative corner checks, forward range guard, out-of-bounds targets, body-frame odometry prediction, and closed-loop navigation with centered/shifted/no obstacles.
- Closed-loop tests use synthetic 2D ray ranges and a kinematic body with biased odometry. They execute the real mapping, scan-matching, planning and path-tracking modules.
- No tests or runtime code pass obstacle coordinates or absolute simulator poses to the planner or the continuous SLAM estimator.

## v2 regression checks

- Numeric map and trajectory fixtures from the reported failed MuJoCo run.
- Confirm that the failed map marks the goal blocked and now returns an explicit diagnostic.
- Replay consistent relative odometry on the recorded motion with simulated ranges; the goal is not falsely painted occupied.
- Verify hard-clearance-preserving recovery from a soft inflation margin; reject physically tighter starts and blocked goals.
- Verify midpoint-frame odometry conversion and IMU yaw wraparound.
- The environment checker now verifies short-distance walking and integrated odometry against a separately evaluated reference displacement.

## Verified in Ubuntu VM (user-provided execution log, 2026-12-04)

Environment: Ubuntu 22.04.5, Python 3.10, MuJoCo 3.2.7, PyTorch 2.5.1+cpu, NumPy 1.26.4, SciPy 1.15.3, OpenCV 4.9.0.

- check_env.py returned status OK, including standing, short-distance walking, simulated lidar and an OSMesa frame.
- Short probe displacement: 0.1180067 m; odometry consistency error: 0.00016445 m.
- run_demo.py v2 completed with success=true and phase=DONE.
- Simulation duration: 80.9 s; observed wall duration: 42.42 s on the user's VM.
- Independently evaluated final goal error: 0.198082 m.
- Robot/environment contact steps: 0.
- Successful plans: 132 / 132 attempts; lidar scans: 405.
- SLAM position RMSE: 0.0343193 m; odometry-only RMSE: 0.0818859 m.
- SLAM position P95: 0.0427671 m; maximum error: 0.0486461 m.

This is one successful centered-box run, not a robustness benchmark. The log shows repeated clearance recovery near the box and repeated arrival/hold transitions near the 0.20 m threshold; smoother tracking and arrival hysteresis remain possible improvements.

## Still to verify

- render_demo.py MP4 generation from this v2 execution has not yet been confirmed by a returned log.
- Full MuJoCo runs with shifted obstacles, wider obstacles and additional random seeds remain to be evaluated.

Algorithm tests and one successful simulation do not establish real-robot safety. Use mission.json from each MuJoCo run as the execution result.
