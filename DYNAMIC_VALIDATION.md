# Dynamic demo validation

Date: 2026-12-04.

## Implemented

- run_dynamic_demo.py: moving-crossing scene, sensor-only wait/release state machine, relative-odometry lidar SLAM, persistence-filtered map updates, preserved A* and range guard, wait/resume metrics and independent arrival/contact checks.
- Crossing box is a scripted kinematic MuJoCo mocap body, moved at each physics substep. It is not a human or a force-driven obstacle.
- Saved mocap positions and phase labels are restored by render_demo.py.
- Static entry points remain available; the separate static repository was not changed by this work.

## Local evidence

All **41 tests passed**: 30 inherited tests, 8 dynamic sensor/state/mapping tests and 3 real-MuJoCo integration checks.

Dynamic tests cover both crossing directions in an analytic closed loop, continuous-clearance hysteresis, invalid-scan fail-closed behavior, ignored side/rear returns, transient hits retained by the range guard, endpoint persistence/gap reset and departed occupancy clearing.

MuJoCo 3.2.7 tests compile a minimal joint fixture using the production scene builder, verify the actual virtual lidar sees the moving box, restore the recorded mocap position and reproduce scans, and confirm actual robot-group/moving-box contact pairs. The full dynamic runner was also executed with that real model/rays/contacts and a deliberately prescribed kinematic robot in place of A1Robot: it reached the goal, waited/resumed, reported zero contacts and wrote moving-obstacle replay/phase arrays.

Local environment: Windows, Python 3.13, NumPy 2.3.5, SciPy 1.16.3; MuJoCo 3.2.7 installed only in a temporary dependency directory. The fixture does not run the pretrained neural gait. No new A1 dynamic-task success or real-hardware result is claimed.

## Pending Ubuntu physical validation

Run check_env.py in the existing Ubuntu 22.04 MuJoCo 3.2.7 / torch 2.5.1+cpu environment, then:

    python -u run_dynamic_demo.py --output outputs/crossing_lr_v1
    python render_demo.py --execution outputs/crossing_lr_v1

Acceptance: success=true, phase=DONE, wait_events>=1, resume_events>=1, collision count/contact steps zero, true goal error<=0.25 m, and a video showing actual stop/wait/resume while the obstacle crosses. Review waiting drift and the planar clearance proxy; that proxy is not a whole-robot mesh distance.

A nonempty run that reaches the goal without a wait/resume interaction is rejected as an unexercised scenario. After the default case passes, repeat other directions, timings, speeds and seeds; independently regress static scenarios.

## References

MuJoCo's official documentation describes externally set mocap position/orientation:
https://github.com/google-deepmind/mujoco/blob/main/doc/programming/simulation.rst
https://github.com/google-deepmind/mujoco/blob/main/doc/modeling.rst

The project remains pinned to MuJoCo 3.2.7; local interface tests check that version's actual behavior. Documentation for newer MuJoCo releases is not treated as proof that this version's interfaces behave identically.

## Returned A1 run v1 and goal-horizon fix v2

The user returned the full default A1 execution log. It failed, and is not counted as successful dynamic validation.

- WAIT_OBSTACLE at 9.3 s; RESUME at 24.7 s (15.4 s waiting).
- No environment contacts or collision events.
- Maximum waiting drift: 0.0091267 m.
- Minimum planar base-clearance proxy: 0.5393801 m (not exact mesh distance).
- SLAM position RMSE: 0.0378774 m.
- Second WAIT_OBSTACLE at 52.6 s: estimated position (2.0215913, 0.0481123), nearest forward-corridor range 1.0968178 m.
- The second wait never released; task timed out at 120.02 simulation seconds, true goal error 0.2413236 m, estimated error 0.2280572 m.

In this scene the moving box has already crossed and is behind the robot at the second stop. The fixed 1.10 m stop / 1.35 m release thresholds incorrectly blocked arrival near the room's end wall.

v2 caps the waiting guard's detection horizon by remaining planned polyline length plus a 0.44 m body margin, with a 0.56 m hard minimum. The release threshold retains the original 0.25 m hysteresis. Without a valid goal route, it uses the original full-distance guard. Detours use polyline length rather than Euclidean goal distance. Raw invalid scans still fail closed, and the independent 0.56 m range guard remains unchanged.

New tests replay the returned nearest-range value, keep crossing detection unchanged away from the goal, retain near-goal close-obstacle stops and hysteresis, exercise missing/invalid routes and detours, and check an actual MuJoCo wall scan near the goal with a small heading offset. That wall fixture's heading is synthetic; no yaw was present in the returned log.

All 50 tests passed locally, including the real MuJoCo interface and kinematic-runner tests. New A1 neural-gait physical acceptance remains pending: use outputs/crossing_lr_v2, preserving the v1 failure. No timeout increase, arrival-tolerance relaxation, collision bypass, obstacle truth label or motion-schedule input was introduced.
