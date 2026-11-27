"""Per-chunk sub-goal planner for the real-robot harness.

The Wall-X tutorial allows rewriting ``instruction`` per chunk ("需要分阶段执行
任务时，可在这一步将 instruction 改成当前子目标").  Doing that inline would stall
the control loop, so this planner runs **in a background thread**:

* ``next_subgoal(request)`` never blocks; it returns whatever sub-goal is ready
  (or ``None`` to keep the original instruction);
* a worker thread looks at the newest real observation, asks the LLM for the next
  sub-goal, and stores it with a cooldown so the model is not called every chunk.

If the LLM is unreachable or slow, the harness keeps forwarding the original
instruction: a planning failure must never stop the robot.

The LLM sees the *real* front camera plus the measured arm state, which is the
same information WALL-X gets.  It is asked for a short, physical sub-task, not for
success claims.
"""
from __future__ import annotations

import base64
import json
import os
import shlex
import threading
import time
import urllib.request
from pathlib import Path

DEFAULT_KEYS = Path(os.environ.get(
    "QUANTA_KEYS_FILE", "/workspace/keys/quanta_keys.env"))

SYSTEM = """You direct a real dual-arm robot that a vision-language-action model is driving.
Given the task, the latest front camera image and the measured arm state, reply with ONLY the next
short sub-task for the action model, in the same language as the task.

Rules:
- One imperative phrase, at most 20 words, describing what the grippers should do next.
- Be concrete about the object and the direction (e.g. "move the right gripper above the tape roll").
- If the task already looks complete, reply exactly: DONE
- Never mention success, scoring or cameras. Never ask a question. Output only the sub-task."""


def read_keys(path: Path) -> dict[str, str]:
    values: dict[str, str] = {}
    if not path.is_file():
        return values
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if not line.startswith("export "):
            continue
        try:
            key, value = line[len("export "):].split("=", 1)
            values[key] = shlex.split(value)[0] if value else ""
        except (ValueError, IndexError):
            continue
    return values


class SubgoalPlanner:
    """Non-blocking sub-goal proposer."""

    def __init__(self, *, interval_s: float = 6.0, keys: Path | None = None,
                 timeout_s: float = 20.0, log_path: Path | None = None):
        keys = read_keys(keys or DEFAULT_KEYS)
        self.api_key = keys.get("LLM_API_KEY", "")
        self.model = keys.get("LLM_MODEL", "deepseek-flash")
        self.base_url = (keys.get("LLM_BASE_URL") or "https://api.deepseek.com/v1").rstrip("/")
        self.interval_s = interval_s
        self.timeout_s = timeout_s
        self.log_path = log_path
        self._lock = threading.Lock()
        self._subgoal: str | None = None
        self._last_call = 0.0
        self._busy = False
        self._latest: dict | None = None
        self._task = ""
        self._stop = threading.Event()
        self._worker: threading.Thread | None = None
        if self.api_key:
            self._worker = threading.Thread(target=self._run, name="subgoal-planner",
                                            daemon=True)
            self._worker.start()

    # -- public API --------------------------------------------------------
    def next_subgoal(self, request: dict) -> str | None:
        """Called from the control loop; never blocks on the network."""
        instruction = str(request.get("instruction") or "").strip()
        if instruction:
            self._task = instruction
        with self._lock:
            self._latest = request
            return self._subgoal

    def stop(self) -> None:
        self._stop.set()

    # -- worker ------------------------------------------------------------
    def _run(self) -> None:
        while not self._stop.wait(1.0):
            with self._lock:
                request = self._latest
                ready = (request is not None and not self._busy and
                         time.time() - self._last_call >= self.interval_s)
                if ready:
                    self._busy = True
                    self._last_call = time.time()
                    self._latest = None
            if not ready:
                continue
            try:
                subgoal = self._ask(request)
            except Exception as error:  # noqa: BLE001
                self._record({"error": f"{type(error).__name__}: {error}"})
            else:
                if subgoal:
                    with self._lock:
                        if subgoal.strip().upper() == "DONE":
                            # Keep the previous sub-goal; declaring the task done is
                            # the agent's decision, not this helper's.
                            self._record({"done_hint": True, "subgoal": subgoal})
                        else:
                            self._subgoal = subgoal
                            self._record({"subgoal": subgoal})
            finally:
                with self._lock:
                    self._busy = False

    def _record(self, entry: dict) -> None:
        entry = {"wall_time": time.time(), **entry}
        if self.log_path:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            with self.log_path.open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(entry, ensure_ascii=False) + "\n")
        print(f"[subgoal] {json.dumps(entry, ensure_ascii=False)[:300]}", flush=True)

    def _ask(self, request: dict) -> str:
        observation = request.get("observation") or {}
        images = observation.get("images") or {}
        front = images.get("front")
        if not isinstance(front, (bytes, bytearray)):
            raise ValueError("observation has no front image")
        state = observation.get("state") or {}
        b64 = base64.b64encode(bytes(front)).decode("ascii")
        prompt = (
            f"Task: {self._task or request.get('instruction')}\n"
            f"Measured state: {json.dumps(state, ensure_ascii=False)[:1200]}\n"
            "What should the grippers do next?")
        payload = {
            "model": self.model,
            "input": [{
                "role": "user",
                "content": [
                    {"type": "input_text", "text": SYSTEM + "\n\n" + prompt},
                    {"type": "input_image",
                     "image_url": f"data:image/jpeg;base64,{b64}"},
                ],
            }],
            "max_output_tokens": 120,
        }
        request_obj = urllib.request.Request(
            f"{self.base_url}/responses",
            data=json.dumps(payload).encode("utf-8"),
            headers={"Authorization": f"Bearer {self.api_key}",
                     "Content-Type": "application/json"},
            method="POST")
        with urllib.request.urlopen(request_obj, timeout=self.timeout_s) as response:
            body = json.loads(response.read().decode("utf-8"))
        text = ""
        for item in body.get("output") or []:
            if item.get("type") == "message":
                for part in item.get("content") or []:
                    if part.get("type") == "output_text":
                        text += part.get("text", "")
        return text.strip().strip('"').split("\n")[0][:200]
