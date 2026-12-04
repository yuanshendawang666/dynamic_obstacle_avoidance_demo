# Third-party notices

## Dog_demo

robot.py adapts A1 locomotion control (observation layout, TorchScript policy invocation, joint ordering and PD control) from:

Dog_demo/experiments/collaborative_semgauss/sim_navigation.py

Original copyright: Copyright (c) 2026 Jiangchen.
Original license: MIT. The complete notice is retained in LICENSE.

The small scan-to-map matching frontend is implemented for this demo, following the same local-correlation approach used by Dog_demo's online_slam.py. It does not copy or claim to reproduce the complete SemGauss-SLAM research system.

## External assets (not distributed)

- MuJoCo Menagerie Unitree A1 model: https://github.com/google-deepmind/mujoco_menagerie
  Tested source version used by the preceding Dog_demo: fb36886b3023db08c198264e1e9956ab202c3e3b.
- SimEnv locomotion policy: https://gitee.com/guoyulun/SimEnv
  Source version used by the preceding Dog_demo: a46d947b069f851493275e0b683cd796f570186c.

Check the upstream licenses and terms for these assets. They are loaded from user-provided local paths; model meshes and trained weights are not bundled here.
