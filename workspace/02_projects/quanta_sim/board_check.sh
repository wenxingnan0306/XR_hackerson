#!/usr/bin/env bash
# Pre-flight checks on the Quanta X1 Pro board. Read-only: moves nothing.
#
#   scp board_check.sh xr@<robot-ip>:~/
#   ssh xr@<robot-ip> 'bash ~/board_check.sh'
#
# It answers the questions that block a first inference run:
#   1. is the client container present and which image version is it?
#   2. is the calibration directory there?
#   3. are the camera and recorder containers up?
#   4. is the official Wall-X API reachable from this network?
#   5. what is the exact inference command, with your key filled in?
set -uo pipefail

KEY="${WALLX_API_KEY:-}"
INSTRUCTION="${INSTRUCTION:-把桌面的螺丝套装和双面胶放进 A 篮}"
EMBODIMENT="${EMBODIMENT:-quanta_x1_pro/gripper-g}"
CLIENT="${CLIENT_CONTAINER:-}"

hr() { printf '%s\n' "------------------------------------------------------------"; }
ok() { printf '  [ok]   %s\n' "$*"; }
warn() { printf '  [warn] %s\n' "$*"; }
bad() { printf '  [fail] %s\n' "$*"; }

hr
echo "1. client container"
hr
if [ -z "$CLIENT" ]; then
  for candidate in ex001_client-robot_client-1 desktop_client-robot_client-1 \
                   desktop-robot_client-1 ex001-robot_client-1; do
    if docker ps --format '{{.Names}}' | grep -qx "$candidate"; then
      CLIENT="$candidate"; break
    fi
  done
fi
if [ -z "$CLIENT" ]; then
  bad "no running client container found; start inference first, or set CLIENT_CONTAINER"
  docker ps --format '  {{.Names}}  {{.Image}}' | head -20
else
  ok "client container: $CLIENT"
  image=$(docker inspect --format '{{.Config.Image}}' "$CLIENT" 2>/dev/null)
  echo "         image: $image"
  case "$image" in
    *v00.13.0[0-9]*|*v00.13.10*) warn "v00.13.09/10 have broken cameras on Orin" ;;
  esac
fi

hr
echo "2. calibration and scripts"
hr
if docker exec "$CLIENT" test -d /opt/xr/config/calibration 2>/dev/null; then
  ok "calibration dir present"
  docker exec "$CLIENT" ls /opt/xr/config/calibration 2>/dev/null | head -10 | sed 's/^/         /'
else
  warn "cannot read /opt/xr/config/calibration from the client container"
fi
SCRIPT="/opt/xr/bot/x2robot_client/share/x2robot_client/scripts/start_ex001.sh"
if docker exec "$CLIENT" test -f "$SCRIPT" 2>/dev/null; then
  ok "start_ex001.sh found"
else
  bad "start_ex001.sh missing; check the client image version"
fi

hr
echo "3. three-camera page (open this in a browser on the same LAN)"
hr
ip=$(hostname -I 2>/dev/null | awk '{print $1}')
if [ -n "${ip:-}" ]; then
  echo "         http://${ip}/xr/config/ex001-cam3.html"
else
  warn "could not determine the robot IP here; use the address you ssh'd to"
fi

hr
echo "4. Wall-X endpoint reachability (from the host, not the container)"
hr
if command -v curl >/dev/null 2>&1; then
  code=$(curl -s -o /dev/null -w '%{http_code}' --max-time 10 \
         https://maas-api.x2robot.com/v1/vla/wallx || echo 000)
  case "$code" in
    000) bad "cannot reach maas-api.x2robot.com (check LAN/proxy/no_proxy)" ;;
    401|403) ok "endpoint reachable (HTTP $code without a key, as expected)" ;;
    *) ok "endpoint reachable (HTTP $code)" ;;
  esac
else
  warn "curl not installed on the host"
fi

hr
echo "5. exact inference command (sync, arms only)"
hr
if [ -z "$KEY" ]; then
  warn "WALLX_API_KEY is empty; re-run with: WALLX_API_KEY=<key> bash board_check.sh"
  redacted="<API_KEY>"
else
  redacted="$KEY"
fi
cat <<EOF

  # on the robot, inside the client container:
  docker exec -it ${CLIENT:-<client-container>} bash

  bash ${SCRIPT} \\
    --attach \\
    --model-address wss://maas-api.x2robot.com/v1/vla/wallx \\
    --infer-type sync \\
    --instruction "${INSTRUCTION}" \\
    --embodiment ${EMBODIMENT} \\
    --return-body '{"car_pose":false,"head_pose":false,"lift":false}' \\
    --infer-params '{"action_horizon":32,"control_dt":0.005,"interpolate_multiplier":7,"async_params":{"algorithm":"sync","api_key":"${redacted}"}}' \\
    --home-on-stop

  # stop: press Ctrl+C once in that terminal (--home-on-stop homes afterwards)
EOF

hr
echo "notes"
hr
cat <<'EOF'
  - Set the waist to 0.44 and head pitch to 0.24 before running (see REAL_ROBOT.md).
  - To route through our harness instead, replace --model-address with
    ws://<laptop-ip>:8001 and drop the api_key from --infer-params.
  - First chunk is slow: CUDA graph warm-up. Wait up to 60 s.
  - Recording: append --record --bag-name "<short name>"
EOF
