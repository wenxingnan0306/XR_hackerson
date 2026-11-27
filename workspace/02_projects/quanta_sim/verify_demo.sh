#!/usr/bin/env bash
# One-shot verification for the Quanta X1 rehearsal stack inside the container.
#
#   bash verify_demo.sh            # unit tests + all nine scripted demos
#   bash verify_demo.sh --quick    # unit tests + D1/D2/D3 case 1 only
#
# It does not need any API key: the scripted policy stands in for the planner.
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PY="$ROOT/.work/quanta-sim-env/bin/python"
SIM="$ROOT/02_projects/quanta_sim"
QUICK=0
[[ "${1:-}" == "--quick" ]] && QUICK=1

cd "$ROOT" || exit 1
export MUJOCO_GL="${MUJOCO_GL:-osmesa}"
export PYTHONDONTWRITEBYTECODE=1

fail=0
step() { echo; echo "===== $* ====="; }

step "0. import + renderer smoke (MUJOCO_GL=$MUJOCO_GL)"
"$PY" - <<'PY' || fail=1
import mujoco, numpy as np
from quanta_sim.scenes import make
scene = make("D1", 1)
scene.reset()
mujoco.mj_forward(scene.model, scene.data)
print("mujoco", mujoco.__version__, "nbody", scene.model.nbody)
print("score", scene.score()["score"])
PY

step "1. unit tests"
( cd "$SIM" && "$PY" -B -m unittest test_quanta_sim test_collision test_wallx_contract test_harness_bridge -v ) || fail=1

if [[ $QUICK -eq 1 ]]; then
  cases=("D1 1" "D2 1" "D3 1")
else
  cases=("D1 1" "D1 2" "D1 3" "D2 1" "D2 2" "D2 3" "D3 1" "D3 2" "D3 3")
fi

for pair in "${cases[@]}"; do
  set -- $pair
  step "2. demo $1 case $2"
  "$PY" -B "$SIM/demo.py" --task "$1" --case "$2" || fail=1
done

step "result"
if [[ $fail -eq 0 ]]; then
  echo "ALL CHECKS PASSED"
else
  echo "SOME CHECKS FAILED (see above)"
fi
exit $fail
