#!/usr/bin/env bash
# Start (or restart) one LLM episode with the localized live console.
#
#   bash start_llm.sh                     # D1 case 1
#   bash start_llm.sh D2 2 12             # task, case, max-turns
#
# Keys are read from QUANTA_KEYS_FILE (default /workspace/keys/quanta_keys.env).
# llm_live.py exports UNI_ROBOT_AGENT_API_KEY and WALLX_API_KEY so both the
# planner and the vla_act tool work in the same process.
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SIM="$ROOT/02_projects/quanta_sim"
TASK="${1:-D1}"
CASE="${2:-1}"
TURNS="${3:-10}"
PORT="${MONITOR_PORT:-8770}"
KEYS="${QUANTA_KEYS_FILE:-$ROOT/keys/quanta_keys.env}"
LOG="$ROOT/.work/quanta-runs/llm_console.log"

cd "$ROOT" || exit 1
mkdir -p "$ROOT/.work/quanta-runs"

# Stop a previous episode without matching this script's own command line.
for pid in $(ls /proc | grep -E '^[0-9]+$'); do
  [ "$pid" = "$$" ] && continue
  cmd=$(tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null) || continue
  case "$cmd" in
    *"quanta_sim/llm_live.py"*|*"uni-robot-agent run"*|*"-m quanta_sim.server"*)
      kill -9 "$pid" 2>/dev/null ;;
  esac
done
sleep 2

export MUJOCO_GL="${MUJOCO_GL:-osmesa}"
export QUANTA_KEYS_FILE="$KEYS"

nohup python -B "$SIM/llm_live.py" \
  --task "$TASK" --case "$CASE" --max-turns "$TURNS" \
  --monitor-host 0.0.0.0 --monitor-port "$PORT" \
  --try-seconds "${TRY_SECONDS:-3600}" \
  --instruction "${INSTRUCTION:-往 A 篮放 1 套螺丝套装、1 卷双面胶。先用 vla_act 做一次粗接近，再用 move 做精调。}" \
  >"$LOG" 2>&1 &

echo "started; log: $LOG"
for _ in $(seq 1 60); do
  if grep -q "dashboard http" "$LOG" 2>/dev/null; then break; fi
  sleep 1
done
cat "$LOG"
