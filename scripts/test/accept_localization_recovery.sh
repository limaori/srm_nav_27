#!/usr/bin/env bash
# Headless by default; --gui opens Gazebo for visual inspection.
set -e
cd "$(dirname "$0")/../.."
source install/setup.bash
export LD_LIBRARY_PATH="$(tr ':' '\n' <<<"$LD_LIBRARY_PATH" | grep -v '^/opt/MVS/' | paste -sd: -)"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
exec python3 -u tests/simulation/fault_recovery_acceptance.py "$@"
