#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
KEYS="${QUANTA_KEYS_FILE:-$ROOT/.work/quanta_keys.env}"
if [ ! -f "$KEYS" ]; then
  echo "missing $KEYS; run: .work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/set_keys.py" >&2
  exit 2
fi
set -a
# shellcheck disable=SC1090
. "$KEYS"
set +a
export UNI_ROBOT_AGENT_API_KEY="${LLM_API_KEY:-}"
export WALLX_API_KEY="${VLA_API_KEY:-}"
export UNI_ROBOT_AGENT_SKILLS_DIR="${UNI_ROBOT_AGENT_SKILLS_DIR:-$ROOT/02_projects/quanta_sim/skills}"

case "${1:-}" in
  llm)
    shift
    exec "$ROOT/.work/quanta-sim-env/bin/uni-robot-agent" run \
      --integration quanta_sim \
      --agent codex \
      --model "${LLM_MODEL:-deepseek-v4.1-flash}" \
      --provider-url "${LLM_BASE_URL:-https://api.ikuncode.ai/v1}" \
      --provider-profile passthrough.responses \
      "$@"
    ;;
  vla)
    shift
    exec "$ROOT/.work/quanta-sim-env/bin/python" -B \
      "$ROOT/02_projects/quanta_sim/wallx_smoke.py" "$@"
    ;;
  scripted)
    shift
    exec "$ROOT/.work/quanta-sim-env/bin/python" -B \
      "$ROOT/02_projects/quanta_sim/ura_monitor_demo.py" "$@"
    ;;
  *)
    echo "usage: $0 llm|vla|scripted ..." >&2
    exit 2
    ;;
esac
