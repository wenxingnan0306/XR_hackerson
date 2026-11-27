"""Probe WALL-X handshake reliability from inside the container.

A cloud endpoint can return transient gateway errors (HTTP 502 on the
WebSocket upgrade), which must not be confused with a credential or protocol
problem.  This prints a success/failure tally so the retry policy can be based
on measurement rather than guesswork.
"""
from __future__ import annotations

import json
import os
import time

from quanta_sim.wallx import WallxClient

attempts = int(os.environ.get("PROBE_ATTEMPTS", "8"))
rows = []
for index in range(attempts):
    started = time.perf_counter()
    client = WallxClient()
    try:
        metadata = client.connect()
        rows.append({"attempt": index + 1, "ok": True,
                     "ms": round((time.perf_counter() - started) * 1000, 1),
                     "horizon": metadata.get("action_horizon")})
    except Exception as error:  # noqa: BLE001
        rows.append({"attempt": index + 1, "ok": False,
                     "ms": round((time.perf_counter() - started) * 1000, 1),
                     "type": type(error).__name__, "error": str(error)[:160]})
    finally:
        client.close()
    time.sleep(0.5)

ok = sum(1 for row in rows if row["ok"])
print(json.dumps({"attempts": attempts, "ok": ok, "failed": attempts - ok, "rows": rows},
                 ensure_ascii=False, indent=2))
