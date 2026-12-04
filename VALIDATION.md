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

## Static benchmark tooling (2026-12-04)

Added a six-scenario, three-seed physical simulation runner and CSV/JSON/Markdown aggregation. Existing navigation decisions and thresholds remain unchanged; contact-episode instrumentation was added beside the existing contact-step count.

Local validation: all 26 tests passed (16 existing algorithm/regression tests plus 10 benchmark tests). New tests cover failure denominators, missing measurements, invalid success claims, contact episodes, partial summaries, a failed preflight, subprocess timeout cleanup, completed-failure preservation on resume, and source-change rejection. Fake subprocess missions are test fixtures only, not MuJoCo evidence.

The 18-run MuJoCo suite has NOT been executed here: the Windows environment lacks the simulation dependencies, and the user's Ubuntu SSH requires interactive authentication. Run benchmark_static.py in the existing Ubuntu virtual environment and evaluate its generated mission reports. The earlier single centered-box result is not substituted into the new benchmark.

## Returned physical benchmark static_suite_v1 and v3 candidate (2026-12-04)

User returned all 18 physical-run diagnostics. Success: 13/18 (72.2%); recorded environment collision events: zero. Empty/center/right: 3/3 each; left: 0/3; narrow and wide: 2/3 each. All five failures reached the 120-second simulation limit.

Evidence from trace.csv and plans.json:
- Left seed 19 remains approximately (-0.708, -0.590) during seconds 100..120 despite 199 successful plans. Its forward commands remain 0.128..0.131 m/s; local range-guard count is zero.
- Left seed 7, narrow seed 42 and wide seed 42 spend long intervals in clearance recovery with a 0.10 m/s command and nearly no translation. Left seed 42 also eventually enters recovery.
- Recovery plans contain short first segments (about 5..10 cm). The old 11 cm waypoint threshold skips those escape points. Stateless waypoint selection can also reselect earlier corners after leaving their arrival radius.

v3 preserves the planner, safety envelopes and task timeout. It retains waypoint progress between replans, reduces the intermediate arrival threshold to 4 cm, maintains a bounded transit-speed floor, and uses up to 0.22 m/s in clearance recovery (the existing environment probe uses 0.22 m/s).

All 30 local tests passed: 26 existing tests plus four tracking regressions. The regressions use four small recorded plan/pose fixtures; a 0.16 m/s dead-zone surrogate exposes the old low-speed stall and tests path completion with the revised tracker. That surrogate is a diagnostic model, not a calibrated gait model. A1 dynamics, contact safety and improvement over 13/18 require a fresh full MuJoCo batch in outputs/static_suite_v2. No v3 physical success claim is made.

## static_suite_v2: user-reported physical retest (2026-12-04)

Following the v3 tracking fix, the user returned the complete summary.md: all 18/18 trials succeeded, with zero reported collision events. The six scenarios and seeds (7, 19, 42) match v1. These are user-executed Ubuntu MuJoCo results; the v2 raw traces have not been imported into this repository.

|Scenario|Success|Mean path (m)|Mean simulation time (s)|Mean SLAM RMSE (m)|Mean recovery entries|
|---|---:|---:|---:|---:|---:|
|Empty|3/3|4.472|39.033|0.031|0.000|
|Centered box|3/3|5.561|49.013|0.030|1.333|
|Left-shifted box|3/3|5.085|44.280|0.031|4.000|
|Right-shifted box|3/3|4.704|39.940|0.032|0.000|
|Narrow box|3/3|5.111|43.460|0.033|0.000|
|Wide box|3/3|5.461|48.320|0.030|0.000|

Overall success increased from 13/18 to 18/18 under this protocol. Completion times are simulation seconds, not wall-clock waiting times. Three repeats per case are an initial validation, not a general reliability guarantee.

The user also rendered and visually reviewed left/seed_7 from v2 and reported smooth motion. This is a user visual assessment, not an automated trajectory smoothness measurement. Left-shifted runs still average four clearance-recovery entries.

Static-obstacle demonstration is accepted as the baseline for a separate dynamic-obstacle project. These results supersede the earlier pending-v3-physical-validation note above; dynamic-obstacle avoidance and real hardware remain unverified.
