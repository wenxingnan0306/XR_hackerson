"""Run and cleanly stop the installed EX001 script when the URA task ends."""
import argparse
import json
import signal
import subprocess
import time
from urllib.parse import urlsplit
from urllib.request import ProxyHandler, build_opener


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--relay", required=True)
    args = parser.parse_args()
    relay = urlsplit(args.relay)
    if relay.scheme != "ws" or not relay.netloc or relay.username:
        raise ValueError("Expected a WebSocket relay address")
    opener = build_opener(ProxyHandler({}))
    health_url = f"http://{relay.netloc}/healthz"

    def status():
        with opener.open(health_url, timeout=2) as response:
            return json.load(response)

    current = status()
    if current.get("closed") or current.get("connected"):
        raise RuntimeError("The relay is closed or already owns a client")
    script = "/opt/xr/bot/x2robot_client/share/x2robot_client/scripts/start_ex001.sh"
    params = {"action_horizon": 32, "control_dt": 0.005, "interpolate_multiplier": 7,
              "async_params": {"api_schema": "public_v2", "normalization": "provided", "algorithm": "sync"}}
    client = subprocess.Popen(["bash", script, "--attach", "--model-address", args.relay,
        "--infer-type", "sync", "--instruction", "Await the Uni Robot Agent action",
        "--embodiment", "quanta_x1_pro/gripper-g", "--return-body",
        '{"car_pose":false,"head_pose":false,"lift":false}', "--infer-params", json.dumps(params)])
    interrupted = False
    try:
        failures = 0
        deadline = time.monotonic() + 500
        while client.poll() is None and time.monotonic() < deadline:
            try:
                if status()["closed"]:
                    break
                failures = 0
            except (OSError, ValueError, KeyError):
                failures += 1
                if failures == 3:
                    break
            time.sleep(0.35)
    finally:
        if client.poll() is None:
            interrupted = True
            client.send_signal(signal.SIGINT)
            client.wait(timeout=38)
    if not interrupted and client.returncode:
        raise SystemExit(client.returncode)


if __name__ == "__main__":
    main()
