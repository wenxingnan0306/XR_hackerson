#!/usr/bin/env bash
# Run one real LLM planning episode against a local D1/D2/D3 rehearsal scene.
#
#   bash llm_smoke.sh                 # D1 case 1, 4 turns
#   bash llm_smoke.sh D2 1 6          # task, case, max-turns
#
# Requires a key file (QUANTA_KEYS_FILE, default /workspace/keys/quanta_keys.env)
# containing LLM_API_KEY / LLM_BASE_URL / LLM_MODEL. Inside Docker the build
# installs this script at /workspace/02_projects/quanta_sim/llm_smoke.sh, so
# `bash /workspace/02_projects/quanta_sim/llm_smoke.sh D1 1 4` also works.
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PY="$ROOT/.work/quanta-sim-env/bin/python"
SIM="$ROOT/02_projects/quanta_sim"
TASK="${1:-D1}"
CASE="${2:-1}"
TURNS="${3:-4}"
ENV_PORT="${ENV_PORT:-18820}"
RUN_ID="llm_${TASK,,}c${CASE}_$(date +%s)"
OUT="$ROOT/.work/quanta-runs/${RUN_ID}"

export PYTHONPATH="$SIM"
export PYTHONDONTWRITEBYTECODE=1
export MUJOCO_GL="${MUJOCO_GL:-osmesa}"
cd "$ROOT" || exit 1
mkdir -p "$OUT"

echo "== environment service: $TASK case $CASE on :$ENV_PORT"
"$PY" -B -m quanta_sim.server --task "$TASK" --case "$CASE" --run-id "$RUN_ID" \
  --output-dir "$OUT/env" --port "$ENV_PORT" >"$OUT/env.log" 2>&1 &
ENV_PID=$!
trap 'kill $ENV_PID 2>/dev/null' EXIT

ready=0
for _ in $(seq 1 120); do
  if "$PY" -c "import sys,urllib.request
try:
    urllib.request.urlopen('http://127.0.0.1:$ENV_PORT/info', timeout=2).read()
except Exception:
    sys.exit(1)" 2>/dev/null; then
    ready=1
    break
  fi
  sleep 1
done
if [[ $ready -ne 1 ]]; then
  echo "environment service failed to start"
  tail -30 "$OUT/env.log"
  exit 1
fi
echo "== environment service ready"

echo "== planner episode via run_lab.sh (model from $QUANTA_KEYS_FILE)"
bash "$SIM/run_lab.sh" llm \
  --env-url "http://127.0.0.1:$ENV_PORT" \
  --max-turns "$TURNS" \
  --reasoning-effort low \
  --tool-return-mode immediate \
  --no-sam3 --task "$TASK" \
  --episode-timeout-s 0 \
  --output-dir "$OUT/run" 2>&1 | tee "$OUT/planner.log"

echo "== artifacts in $OUT"
find "$OUT/run" -maxdepth 2 -name 'result.json' -print 2>/dev/null
