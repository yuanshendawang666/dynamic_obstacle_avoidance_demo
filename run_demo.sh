#!/usr/bin/env bash
# Reuse the active MuJoCo environment; run physics/SLAM first, render separately.
set -euo pipefail
cd "$(dirname "$0")"
export MUJOCO_GL="${MUJOCO_GL:-osmesa}"
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-2}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-2}"
python -u run_demo.py "$@"
