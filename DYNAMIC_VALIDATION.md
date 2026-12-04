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
