#!/usr/bin/env bash
# Run the uni-robot-agent framework on THIS machine and drive the real robot.
#
#   bash 02_projects/quanta_sim/run_real.sh doctor     # 0. can we reach the robot?
#   bash 02_projects/quanta_sim/run_real.sh probe      # 1. read-only robot survey
#   bash 02_projects/quanta_sim/run_real.sh fk         # 2. decide flange vs tool point
#   bash 02_projects/quanta_sim/run_real.sh env        # 3. serve the read-only environment
#   bash 02_projects/quanta_sim/run_real.sh agent      # 4. run the LLM agent
#   bash 02_projects/quanta_sim/run_real.sh monitor    #    (optional) dashboard
#
# Environment:
#   ROBOT_HOST   robot IP reachable from here (e.g. 192.168.10.1)
#   ROBOT_PORT   SDK gRPC port, default 50051
#   QUANTA_KEYS_FILE  key file with LLM_API_KEY / VLA_API_KEY
#
# This uses the *real* venv (.work/quanta-real-env) because x2robot pins
# numpy 1.26.4, which cannot share an environment with MuJoCo's numpy 2.5.5.
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SIM="$ROOT/02_projects/quanta_sim"
export PYTHONPATH="$SIM${PYTHONPATH:+:$PYTHONPATH}"
REAL="$ROOT/.work/quanta-real-env"
PY="$REAL/bin/python"
CLI="$REAL/bin/uni-robot-agent"
KEYS="${QUANTA_KEYS_FILE:-$ROOT/keys/quanta_keys.env}"
SERVER_ARGS=()
if [[ -v ROBOT_HOST || -v ROBOT_PORT ]]; then
    SERVER_ARGS=(--server "${ROBOT_HOST:-192.168.10.1}:${ROBOT_PORT:-50051}")
fi
ROBOT_HOST="${ROBOT_HOST:-192.168.10.1}"
ROBOT_PORT="${ROBOT_PORT:-50051}"
CONFIG="${REAL_ROBOT_CONFIG:-$SIM/real_robot.json}"
RUNS="$ROOT/.work/quanta-real-runs"

hr() { printf '%s\n' "------------------------------------------------------------"; }
die() { printf 'error: %s\n' "$*" >&2; exit 1; }

need_env() {
    [ -x "$PY" ] || die "real venv missing; run: bash 02_projects/quanta_sim/install_real_env.sh"
}

case "${1:-}" in
doctor)
    hr; echo "python"; hr
    need_env; "$PY" -V
    hr; echo "SDK"; hr
    "$PY" -c "import x2robot; print('x2robot', getattr(x2robot,'__version__','<no version>'))" \
        || die "x2robot not importable in $REAL"
    hr; echo "network to $ROBOT_HOST:$ROBOT_PORT"; hr
    if command -v ping >/dev/null 2>&1; then
        ping -c 2 -W 2 "$ROBOT_HOST" >/dev/null 2>&1 \
            && echo "  [ok]   ping $ROBOT_HOST" \
            || echo "  [warn] ping failed (ICMP may be blocked; keep going)"
    fi
    "$PY" - "$ROBOT_HOST" "$ROBOT_PORT" <<'PY' || exit 1
import socket, sys
host, port = sys.argv[1], int(sys.argv[2])
try:
    with socket.create_connection((host, port), timeout=4):
        print(f"  [ok]   TCP {host}:{port} reachable")
except Exception as error:
    print(f"  [fail] TCP {host}:{port}: {type(error).__name__}: {error}")
    print("         check the LAN cable, the subnet (192.168.10.x) and that")
    print("         the robot's SDK service is running")
    raise SystemExit(1)
PY
    ;;
probe)
    hr; echo "read-only robot survey"; hr
    need_env
    "$PY" -B "$SIM/robot_probe.py" --server "$ROBOT_HOST:$ROBOT_PORT" \
        --no-takeover --out "$RUNS/probe" "${@:2}" || exit $?
    echo
    echo "report: $RUNS/probe/robot_probe_report.json"
    echo "next:   bash 02_projects/quanta_sim/run_real.sh fk"
    ;;
fk)
    hr; echo "decide: does the SDK report the flange or a tool point?"; hr
    need_env
    report="$RUNS/probe/robot_probe_report.json"
    [ -f "$report" ] || die "no probe report; run 'run_real.sh probe' first"
    SIM_PY="$ROOT/.work/quanta-sim-env/bin/python"
    [ -x "$SIM_PY" ] || die "FK comparison requires the simulation venv"
    "$SIM_PY" -B "$SIM/compare_fk.py" "$report" || exit $?
    echo
    echo "Check the SDK reference point and coordinate frame before changing $CONFIG."
    ;;
env)
    hr; echo "serving the real environment"; hr
    need_env
    mkdir -p "$RUNS/env"
    [ -f "$CONFIG" ] || die "missing $CONFIG"
    "$PY" -B -m quanta_sim.real_server \
        --config "$CONFIG" "${SERVER_ARGS[@]}" --run-id "real_$(date +%s)" \
        --output-dir "$RUNS/env/run_$(date +%s)" \
        --port "${ENV_PORT:-18840}" "${@:2}"
    ;;
agent)
    hr; echo "agent against the real robot"; hr
    need_env
    ENV_URL="${ENV_URL:-http://127.0.0.1:${ENV_PORT:-18840}}"
    keys_ok=0
    if [ -f "$KEYS" ]; then
        set -a; . "$KEYS"; set +a; keys_ok=1
    fi
    [ "$keys_ok" = 1 ] || die "missing $KEYS (LLM_API_KEY / VLA_API_KEY)"
    export UNI_ROBOT_AGENT_API_KEY="${LLM_API_KEY:-}"
    export WALLX_API_KEY="${VLA_API_KEY:-}"
    export UNI_ROBOT_AGENT_SKILLS_DIR="${UNI_ROBOT_AGENT_SKILLS_DIR:-$SIM/skills}"
    [ -n "$UNI_ROBOT_AGENT_API_KEY" ] || die "LLM_API_KEY empty in $KEYS"
    echo "env:   $ENV_URL"
    echo "model: ${LLM_MODEL:-deepseek-flash}"
    mkdir -p "$RUNS/agent"
    "$CLI" run --integration quanta_real \
        --env-url "$ENV_URL" \
        --agent codex --model "${LLM_MODEL:-deepseek-flash}" \
        --provider-url "${LLM_BASE_URL:-https://api.deepseek.com/v1}" \
        --provider-profile passthrough.responses \
        --reasoning-effort low \
        --max-turns "${MAX_TURNS:-12}" \
        --tool-return-mode immediate --no-sam3 \
        --episode-timeout-s 0 \
        --monitor --monitor-host 0.0.0.0 --monitor-port "${MONITOR_PORT:-8775}" \
        --output-dir "$RUNS/agent/$(date +%s)" "${@:2}"
    ;;
monitor)
    need_env
    dir="${2:-$RUNS/agent}"
    exec "$CLI" monitor --run-dir "$dir" --host 0.0.0.0 --port "${MONITOR_PORT:-8775}"
    ;;
*)
    sed -n '2,20p' "$0"
    exit 2
    ;;
esac
