#!/usr/bin/env bash
# Create a separate venv for real-robot control and install the official
# x2robot SDK there.
#
#   bash 02_projects/quanta_sim/install_real_env.sh
#
# Why a second venv: x2robot pins numpy==1.26.4 while the simulator venv uses
# numpy 2.5.5 (needed by MuJoCo 3.3.2 here).  Sharing one environment would break
# one side or the other, so real control gets its own:
#
#   .work/quanta-sim-env   MuJoCo + scenes + WALL-X client   (simulation)
#   .work/quanta-real-env  x2robot SDK + URA client          (real robot)
#
# The robot-facing code (harness_bridge, wallx, real_backend) imports nothing from
# MuJoCo, so it runs in the real venv unchanged.
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SIM="$ROOT/02_projects/quanta_sim"
REAL="$ROOT/.work/quanta-real-env"
SDK_WHL="${X2ROBOT_WHEEL:-$ROOT/02_projects/quanta_sim/vendor/x2robot-1.1.2-py3-none-any.whl}"
PIP_INDEX="${PIP_INDEX_URL:-https://mirrors.ustc.edu.cn/pypi/simple}"
PIP_EXTRA="${PIP_EXTRA_INDEX_URL:-https://pypi.org/simple}"

# Network rule on this machine: either the 7897 proxy, or a domestic mirror.
# Measured in this container, the domestic mirror is 3x faster *without* a proxy
# (USTC 2.21 MB/s direct vs 0.73 MB/s through 7897), so the mirror path must not
# inherit any proxy setting. Foreign-only needs (Docker Hub) keep using 7897 at
# the Docker Desktop level, which this does not touch.
export HTTP_PROXY= HTTPS_PROXY= http_proxy= https_proxy=
export NO_PROXY="*" no_proxy="*"

hr() { printf '%s\n' "------------------------------------------------------------"; }
hr; echo "1. venv at $REAL"; hr
if [ ! -x "$REAL/bin/python" ]; then
    python3 -m venv "$REAL" || { echo "venv creation failed"; exit 1; }
fi
"$REAL/bin/python" -V

hr; echo "2. the x2robot wheel"; hr
if [ ! -f "$SDK_WHL" ]; then
    mkdir -p "$(dirname "$SDK_WHL")"
    echo "downloading v1.1.2 from the official release..."
    # The wheel is 44 KB and only on GitHub, so this one hop uses the 7897 proxy
    # when it exists; otherwise it goes direct.
    proxy_args=()
    for candidate in "http://127.0.0.1:7897" "http://host.docker.internal:7897"; do
        if curl -s -o /dev/null --max-time 4 -x "$candidate" https://api.github.com/ 2>/dev/null; then
            proxy_args=(--proxy "$candidate"); break
        fi
    done
    if [ ${#proxy_args[@]} -gt 0 ]; then
        echo "  via proxy ${proxy_args[1]}"
    else
        echo "  no proxy reachable; trying direct"
    fi
    curl -fL --retry 3 -o "$SDK_WHL" "${proxy_args[@]}" \
        "https://github.com/X-Square-Robot/sdk_robot/releases/download/v1.1.2/x2robot-1.1.2-py3-none-any.whl" \
        || { echo "download failed; put the wheel at $SDK_WHL"; exit 1; }
fi
ls -l "$SDK_WHL"

hr; echo "3. install SDK + robot-facing deps"; hr
"$REAL/bin/pip" install --upgrade pip wheel setuptools \
    --index-url "$PIP_INDEX" --extra-index-url "$PIP_EXTRA" \
    --retries 10 --timeout 120 --progress-bar off || exit 1

# x2robot does not pin opencv/scipy, and pip's backtracking across their many
# releases stalls for minutes.  These constraints are compatible with the SDK's
# own pins (numpy 1.26.4) and make the resolve deterministic.
cat > /tmp/x2robot-constraints.txt <<'CONSTRAINTS'
numpy==1.26.4
opencv-python==4.11.0.86
scipy==1.13.1
grpcio==1.76.0
grpcio-tools==1.76.0
pillow==11.3.0
CONSTRAINTS
"$REAL/bin/pip" install "$SDK_WHL" -c /tmp/x2robot-constraints.txt \
    --index-url "$PIP_INDEX" --extra-index-url "$PIP_EXTRA" \
    --retries 10 --timeout 120 --progress-bar off || exit 1
# The harness and the WALL-X client need these; URA needs its own runtime deps.
"$REAL/bin/pip" install "websockets>=15,<18" "msgpack>=1,<2" "msgpack-numpy>=0.4.8,<0.5" \
    fastapi uvicorn httpx rich \
    -c /tmp/x2robot-constraints.txt \
    --index-url "$PIP_INDEX" --extra-index-url "$PIP_EXTRA" \
    --retries 10 --timeout 120 --progress-bar off || exit 1

hr; echo "4. install URA into the real venv"; hr
# URA's runtime deps explicitly (the simulator venv gets them from
# requirements.txt; here they must be listed because numpy is pinned).
"$REAL/bin/pip" install "jsonschema>=4.18" "huggingface-hub<2,>=0.28" textual \
    -c /tmp/x2robot-constraints.txt \
    --index-url "$PIP_INDEX" --extra-index-url "$PIP_EXTRA" \
    --retries 10 --timeout 120 --progress-bar off || exit 1
"$REAL/bin/pip" install -e "$ROOT/01_sources/repos/Open-RUA__uni-robot-agent" \
    --no-deps || exit 1

hr; echo "5. register quanta_real with the CLI"; hr
"$REAL/bin/python" -B "$SIM/install_native.py" || exit 1

hr; echo "6. verify"; hr
"$REAL/bin/python" - <<'PY'
import sys
problems = []

def check(label, fn):
    try:
        value = fn()
    except Exception as error:  # noqa: BLE001
        problems.append(f"{label}: {type(error).__name__}: {error}")
        print(f"  [fail] {label}: {type(error).__name__}: {error}")
    else:
        print(f"  [ok]   {label}: {value}")

check("python", lambda: sys.version.split()[0])
check("numpy", lambda: __import__("numpy").__version__)
check("x2robot", lambda: getattr(__import__("x2robot"), "__version__", "imported"))
check("x2robot.connect", lambda: __import__("x2robot").connect.__name__)
check("websockets", lambda: __import__("websockets").__version__)
check("msgpack", lambda: __import__("msgpack").version)
check("uni_robot_agent", lambda: __import__("uni_robot_agent").__file__)
sys.path.insert(0, "02_projects/quanta_sim")
sys.path.insert(0, "02_projects/quanta_sim/ura_integration")
check("quanta_sim.wallx", lambda: __import__("quanta_sim.wallx", fromlist=["x"]).ENDPOINT)
check("harness_bridge", lambda: __import__("harness_bridge").HORIZON)
check("subgoal_planner", lambda: __import__("subgoal_planner").SubgoalPlanner.__name__)
check("real_backend", lambda: __import__(
    "quanta_sim.real_backend", fromlist=["x"]).QuantaRealBackend.__name__)

mujoco_present = True
try:
    __import__("mujoco")
except Exception:  # noqa: BLE001
    mujoco_present = False
print(f"  [info] mujoco installed here: {mujoco_present} "
      f"(expected False; simulation stays in .work/quanta-sim-env)")

print()
if problems:
    print(f"FAILED: {len(problems)} problem(s)")
    raise SystemExit(1)
print("real-robot environment ready")
PY
