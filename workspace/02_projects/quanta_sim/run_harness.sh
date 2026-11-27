#!/usr/bin/env bash
# Path A: run the URA-side harness on THIS computer, drive the real robot through
# the official client. The robot's client executes motion; we decide and check.
#
#   bash 02_projects/quanta_sim/run_harness.sh start      # start the relay
#   bash 02_projects/quanta_sim/run_harness.sh client     # print the robot command
#   bash 02_projects/quanta_sim/run_harness.sh test       # self-test with sim data
#   bash 02_projects/quanta_sim/run_harness.sh replay     # review a recorded session
#   bash 02_projects/quanta_sim/run_harness.sh stop
#
# Environment:
#   HARNESS_PORT   default 8001
#   HARNESS_MODE   passthrough | clamp | subgoal   (start with passthrough)
#   WALLX_API_KEY  VLA key; falls back to VLA_API_KEY in QUANTA_KEYS_FILE
#   LAN_IP         this computer's LAN address the robot can reach
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SIM="$ROOT/02_projects/quanta_sim"
KEYS="${QUANTA_KEYS_FILE:-$ROOT/keys/quanta_keys.env}"
PORT="${HARNESS_PORT:-8001}"
MODE="${HARNESS_MODE:-passthrough}"
RUNS="${HARNESS_RUNS:-$ROOT/.work/harness-runs}"
PIDFILE="$RUNS/harness.pid"
LOG="$RUNS/harness.log"

# The harness imports nothing from MuJoCo, so either venv can run it. Prefer the
# simulator venv because the self-test needs MuJoCo to fake the robot client;
# fall back to the real venv (which has the SDK) when the simulator one is absent.
SIM_PY="$ROOT/.work/quanta-sim-env/bin/python"
REAL_PY="$ROOT/.work/quanta-real-env/bin/python"
if [ -x "$SIM_PY" ]; then PY="$SIM_PY"; elif [ -x "$REAL_PY" ]; then PY="$REAL_PY"; else PY=python3; fi

# Network rule for this machine: mirror sources, no proxy (3x faster measured).
export HTTP_PROXY= HTTPS_PROXY= http_proxy= https_proxy=
export NO_PROXY="*" no_proxy="*"

hr() { printf '%s\n' "------------------------------------------------------------"; }

lan_ip() {
    if [ -n "${LAN_IP:-}" ]; then echo "$LAN_IP"; return; fi
    # Collect every IPv4 this machine has, then drop obvious container/virtual
    # ranges: 172.16/12 is Docker's default bridge, 127/8 is loopback. What is
    # left is normally the LAN address the robot can reach.
    local candidates=""
    if command -v ip >/dev/null 2>&1; then
        candidates=$(ip -4 -o addr show scope global 2>/dev/null \
                     | awk '{print $4}' | cut -d/ -f1)
    fi
    if [ -z "$candidates" ]; then
        candidates=$(hostname -I 2>/dev/null | tr ' ' '\n')
    fi
    local filtered
    filtered=$(printf '%s\n' $candidates \
        | grep -E '^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$' \
        | grep -vE '^(127\.|169\.254\.|172\.1[6-9]\.|172\.2[0-9]\.|172\.3[01]\.)' \
        | head -1)
    if [ -n "${filtered:-}" ]; then echo "$filtered"; return; fi

    # Nothing LAN-like: say so loudly rather than print an unreachable address.
    echo ""
}

load_key() {
    if [ -z "${WALLX_API_KEY:-}" ] && [ -f "$KEYS" ]; then
        # shellcheck disable=SC1090
        set -a; . "$KEYS"; set +a
        export WALLX_API_KEY="${VLA_API_KEY:-}"
    fi
}

client_command() {
    local ip instruction quoted_instruction container quoted_container
    ip="$(lan_ip)"
    instruction="${INSTRUCTION:-把桌面的螺丝套装和双面胶放进 A 篮}"
    container="${CLIENT_CONTAINER:-ex001_client-robot_client-1}"
    printf -v quoted_instruction '%q' "$instruction"
    printf -v quoted_container '%q' "$container"
    hr
    if [ -z "$ip" ]; then
        cat <<'WARN'
WARNING: could not determine a LAN address for this computer.
         Set it explicitly, because the robot must reach YOU, not a container IP:

             LAN_IP=192.168.x.x bash 02_projects/quanta_sim/run_harness.sh client

         (On Windows, find it with: ipconfig  ->  the adapter you share with
          the robot, e.g. 192.168.10.10 if the robot is 192.168.10.1.)
WARN
        ip="<THIS-COMPUTER-LAN-IP>"
    fi
    echo "on the robot, inside the client container:"
    hr
    cat <<EOF
docker exec -it ${quoted_container} bash

bash /opt/xr/bot/x2robot_client/share/x2robot_client/scripts/start_ex001.sh \\
  --attach \\
  --model-address ws://${ip}:${PORT} \\
  --infer-type sync \\
  --instruction ${quoted_instruction} \\
  --embodiment quanta_x1_pro/gripper-g \\
  --return-body '{"car_pose":false,"head_pose":false,"lift":false}' \\
  --infer-params '{"action_horizon":32,"control_dt":0.005,"interpolate_multiplier":7,"async_params":{"api_schema":"public_v2","normalization":"provided","algorithm":"sync"}}' \\
  --home-on-stop
EOF
    hr
    echo "note: no api_key in that command - the harness holds it."
    echo "      stop with a single Ctrl+C in that terminal."
    hr
    echo "first verify the robot can reach this computer:"
    echo "  on the robot:  ping ${ip}"
    echo "  this computer: firewall allows inbound TCP ${PORT}"
}

case "${1:-}" in
start)
    load_key
    [ -n "${WALLX_API_KEY:-}" ] || { echo "error: WALLX_API_KEY/VLA_API_KEY missing" >&2; exit 2; }
    mkdir -p "$RUNS"
    if [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
        echo "already running (pid $(cat "$PIDFILE")); stop it first"
        exit 0
    fi
    hr; echo "starting harness: mode=$MODE port=$PORT"; hr
    extra=()
    case "$MODE" in
        clamp)
            ws="${WORKSPACE_JSON:-$RUNS/workspace.json}"
            if [ ! -f "$ws" ]; then
                cat > "$ws" <<'JSON'
{"x": [0.20, 0.75], "y": [-0.45, 0.45], "z": [0.80, 1.25]}
JSON
                echo "wrote default workspace box to $ws - MEASURE IT on site"
            fi
            extra+=(--workspace-json "$ws"
                    --max-position-jump-m "${MAX_JUMP_M:-0.02}"
                    --gripper-max "${GRIPPER_MAX:-1.526}")
            ;;
        subgoal) extra+=(--subgoal-interval "${SUBGOAL_INTERVAL:-6}") ;;
    esac
    if [ -n "${MAX_CHUNKS:-}" ]; then extra+=(--max-chunks "$MAX_CHUNKS"); fi
    nohup "$PY" -B "$SIM/harness_bridge.py" \
        --host 0.0.0.0 --port "$PORT" --mode "$MODE" \
        --record "$RUNS/session_$(date +%Y%m%d_%H%M%S)" \
        "${extra[@]}" > "$LOG" 2>&1 &
    echo $! > "$PIDFILE"
    sleep 2
    sed -n '1,6p' "$LOG"
    client_command
    ;;
client)
    client_command
    ;;
stop)
    if [ -f "$PIDFILE" ]; then
        pid=$(cat "$PIDFILE")
        if kill -0 "$pid" 2>/dev/null; then
            kill "$pid" && echo "stopped harness pid $pid"
        else
            echo "harness not running"
        fi
        rm -f "$PIDFILE"
    else
        echo "no pid file"
    fi
    echo "remember to stop client inference on the robot too."
    ;;
test)
    load_key
    [ -n "${WALLX_API_KEY:-}" ] || { echo "error: WALLX_API_KEY missing" >&2; exit 2; }
    export WALLX_API_KEY
    mkdir -p "$RUNS" || exit 1
    hr; echo "1. start a throwaway harness on :$((PORT + 1))"; hr
    "$PY" -B "$SIM/harness_bridge.py" --port $((PORT + 1)) --mode passthrough \
        --max-chunks 3 > "$RUNS/selftest_bridge.log" 2>&1 &
    bridge=$!
    sleep 3
    hr; echo "2. simulate the robot client"; hr
    ( cd "$ROOT" && QUANTA_KEYS_FILE="$KEYS" \
      .work/quanta-sim-env/bin/python -B "$SIM/harness_selftest.py" \
        --port $((PORT + 1)) --chunks 3 )
    status=$?
    kill "$bridge" 2>/dev/null
    hr
    if [ $status -eq 0 ]; then
        echo "harness relay OK - the middle layer is transparent."
        echo "next: run_harness.sh start, then run_harness.sh client"
    else
        echo "self-test failed; see $RUNS/selftest_bridge.log"
    fi
    exit $status
    ;;
replay)
    latest=$(ls -dt "$RUNS"/session_* 2>/dev/null | head -1)
    [ -n "${latest:-}" ] || { echo "no recorded sessions under $RUNS"; exit 2; }
    hr; echo "recorded session: $latest"; hr
    echo "chunks: $(wc -l < "$latest/chunks.jsonl" 2>/dev/null || echo 0)"
    python3 - "$latest" <<'PY'
import json, sys
from pathlib import Path
root = Path(sys.argv[1])
rows = [json.loads(line) for line in (root / "chunks.jsonl").read_text().splitlines() if line.strip()]
if not rows:
    raise SystemExit("no chunks recorded")
print(f"{'#':>3} {'instruction':40} {'first gripper':>14} {'images':>7}")
for row in rows[-12:]:
    instr = (row.get("instruction") or "")[:40]
    grip = row.get("gripper_first") or {}
    both = ",".join(f"{k[:1]}={v}" for k, v in grip.items() if v is not None)
    print(f"{row['index']:>3} {instr:40} {both:>14} {len(row.get('images') or {}):>7}")
errors = [r for r in rows if r.get("error")]
if errors:
    print(f"\nAPI errors: {len(errors)} (first: {errors[0]['error']})")
print(f"\nfolders with images: {len([p for p in root.iterdir() if p.is_dir()])}")
PY
    ;;
*)
    sed -n '2,16p' "$0"
    exit 2
    ;;
esac
