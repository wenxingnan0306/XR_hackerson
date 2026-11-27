"""Local web control panel for the Quanta D1/D2/D3 rehearsal scenes.

Open http://127.0.0.1:8890 in a browser.  The page shows the three simulator
cameras and can start a fresh episode or run the deterministic URA policy.
The simulation and URA Session run in this process; the environment service is
a child process owned by the panel.
"""
from __future__ import annotations

import argparse
import atexit
import json
import os
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path

import uvicorn
from fastapi import FastAPI
from fastapi.responses import HTMLResponse, Response

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
PY = ROOT / ".work/quanta-sim-env/bin/python"
RUNS = ROOT / ".work/quanta-gui"

sys.path.insert(0, str(HERE / "ura_integration"))
import quanta_bridge  # noqa: E402
from uni_robot_agent.integrations import _INTEGRATION_REGISTRY  # noqa: E402

_INTEGRATION_REGISTRY["quanta_sim"] = quanta_bridge

import demo  # noqa: E402

LOCK = threading.RLock()
ACTIVE: "Episode | None" = None


def wait_for(url: str, timeout: float = 60.0) -> None:
    deadline = time.time() + timeout
    last = None
    while time.time() < deadline:
        try:
            with urllib.request.urlopen(url + "/info", timeout=2) as response:
                if response.status == 200:
                    return
        except Exception as error:  # noqa: BLE001
            last = error
            time.sleep(0.4)
    raise RuntimeError(f"环境服务未启动: {last}")


def free_port(start: int = 18820) -> int:
    import socket

    for port in range(start, start + 30):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            if sock.connect_ex(("127.0.0.1", port)) != 0:
                return port
    raise RuntimeError("no free local port")


class Episode:
    def __init__(self, task: str, case: int):
        self.task, self.case = task, case
        self.port = free_port()
        self.output = RUNS / f"{task.lower()}c{case}_{int(time.time())}"
        self.output.mkdir(parents=True, exist_ok=True)
        self.server: subprocess.Popen | None = None
        self.session = None
        self.tools: demo.Tools | None = None
        self.status = "starting"
        self.message = ""
        self.result = None
        self.thread: threading.Thread | None = None
        self.frames: dict[str, bytes] = {}
        self.history: list[dict] = []
        self.lock = threading.RLock()

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self.port}"

    def log(self, text: str) -> None:
        self.message = text
        print(f"[gui] {text}", flush=True)

    def start(self) -> None:
        env = dict(os.environ, PYTHONPATH=str(HERE))
        log_file = open(self.output / "server.log", "wb")
        self.server = subprocess.Popen([
            str(PY), "-B", "-m", "quanta_sim.server", "--task", self.task,
            "--case", str(self.case), "--run-id", f"gui_{self.task}_{self.case}",
            "--output-dir", str(self.output / "environment"), "--port", str(self.port),
        ], cwd=str(ROOT), env=env, stdout=log_file, stderr=subprocess.STDOUT)
        wait_for(self.url)
        from uni_robot_agent import Session, SessionConfig

        config = SessionConfig(
            integration="quanta_sim", env_url=self.url, no_sam3=True,
            tool_return_mode="immediate",
            output_dir=str(self.output / "session"),
        )
        self.session = Session(config)
        self.session.start()
        self.tools = demo.Tools(self.session)
        self.tools.capture()
        self.status = "ready"
        self.log("场景就绪，可以运行脚本策略")

    def run(self) -> None:
        with self.lock:
            if self.status not in {"ready", "done", "error"} or self.tools is None:
                return
            self.status = "running"
            self.log("脚本策略运行中…")
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self) -> None:
        try:
            self.tools.capture()
            if self.task == "D1":
                demo.policy_d1(self.tools, self.case)
            elif self.task == "D2":
                demo.policy_d2(self.tools, self.case)
            else:
                demo.policy_d3(self.tools, self.case)
            self.tools.capture()
            self.result = self.session.finish()
            self.status = "done"
            success = None if self.result is None else self.result.task_success
            score = None
            if self.result is not None:
                score = self.result.record.get("score")
                if isinstance(score, dict):
                    score = score.get("score")
            self.log(f"回合结束 task_success={success} score={score}")
        except Exception as error:  # noqa: BLE001
            self.status = "error"
            self.log(f"{type(error).__name__}: {error}")

    def close(self) -> None:
        try:
            if self.session is not None:
                self.session.close()
        except Exception:  # noqa: BLE001
            pass
        self.session = None
        if self.server is not None:
            self.server.terminate()
            try:
                self.server.wait(timeout=8)
            except subprocess.TimeoutExpired:
                self.server.kill()
            self.server = None

    def frame(self, camera: str) -> bytes | None:
        try:
            with urllib.request.urlopen(self.url + "/snapshots/latest", timeout=2) as response:
                manifest = json.load(response)
            ref = manifest.get("cameras", {}).get(camera, {}).get("rgb")
            if not ref:
                return self.frames.get(camera)
            with urllib.request.urlopen(self.url + f"/artifacts/{ref['artifact_id']}", timeout=2) as response:
                data = response.read()
            self.frames[camera] = data
            return data
        except Exception:  # noqa: BLE001
            return self.frames.get(camera)

    def live_stream(self, camera: str, fps: int = 60):
        """Relay the environment service's continuous MJPEG stream.

        ``frame()`` reads archived snapshots, which only change at tool
        boundaries, so a long ``move`` appears frozen.  The stream renders the
        current simulator state instead.
        """
        if self.server is None:
            raise RuntimeError("no live episode")
        url = f"{self.url}/live.mjpg?camera={camera}&fps={min(max(fps, 1), 60)}"
        return urllib.request.urlopen(url, timeout=30)

    def snapshot(self) -> dict:
        history = [] if self.tools is None else self.tools.history[-10:]
        score = None
        success = None
        if self.result is not None:
            success = self.result.task_success
            score = self.result.record.get("score")
            if isinstance(score, dict):
                score = score.get("score")
        return {
            "task": self.task, "case": self.case, "status": self.status,
            "message": self.message, "success": success, "score": score,
            "tool_calls": 0 if self.tools is None else len(self.tools.history),
            "history": history,
            "server_url": self.url if self.server is not None else None,
        }


def new_episode(task: str, case: int) -> Episode:
    global ACTIVE
    with LOCK:
        if ACTIVE is not None:
            ACTIVE.close()
        ACTIVE = Episode(task, case)
    threading.Thread(target=ACTIVE.start, daemon=True).start()
    return ACTIVE


app = FastAPI(title="Quanta rehearsal GUI")


@app.get("/", response_class=HTMLResponse)
def index() -> str:
    return INDEX


@app.get("/api/status")
def status() -> dict:
    active = ACTIVE
    if active is None:
        return {"status": "empty"}
    return active.snapshot()


@app.post("/api/new")
def api_new(task: str = "D1", case: int = 1) -> dict:
    episode = new_episode(task, case)
    return {"ok": True, "task": episode.task, "case": episode.case}


@app.post("/api/run")
def api_run() -> dict:
    active = ACTIVE
    if active is None:
        return {"ok": False, "error": "no episode"}
    active.run()
    return {"ok": True}


@app.get("/frame/{camera}")
def frame(camera: str) -> Response:
    active = ACTIVE
    if active is None:
        return Response(status_code=404)
    data = active.frame(camera)
    if data is None:
        return Response(status_code=204)
    return Response(content=data, media_type="image/png",
                    headers={"Cache-Control": "no-store, max-age=0"})


@app.get("/live/{camera}")
def live(camera: str, fps: int = 60):
    """Continuous MJPEG relay of the current simulator state."""
    from fastapi.responses import StreamingResponse

    active = ACTIVE
    if active is None or active.server is None:
        return Response(status_code=404)
    if camera not in ("front", "left_wrist", "right_wrist"):
        return Response(status_code=400)

    def relay():
        upstream = None
        try:
            upstream = active.live_stream(camera, fps)
            # Pass the multipart body through unchanged; each part is one JPEG.
            while True:
                chunk = upstream.read(65536)
                if not chunk:
                    break
                yield chunk
        except Exception:  # noqa: BLE001
            return
        finally:
            if upstream is not None:
                upstream.close()

    return StreamingResponse(relay(), media_type="multipart/x-mixed-replace; boundary=frame",
                             headers={"Cache-Control": "no-store"})


INDEX = """<!doctype html>
<html lang="zh">
<head>
<meta charset="utf-8">
<title>Quanta X1 Pro · 杂活研究院排练场</title>
<style>
:root { color-scheme: dark; --bg:#101318; --panel:#181d24; --line:#2b333e;
        --ink:#e8edf3; --muted:#8d9aa9; --accent:#7dc4a5; --warn:#e6b36a; }
* { box-sizing: border-box; }
body { margin:0; background:var(--bg); color:var(--ink);
       font:14px/1.5 ui-sans-serif, system-ui, "Noto Sans SC", sans-serif; }
header { padding:18px 24px; border-bottom:1px solid var(--line);
         display:flex; justify-content:space-between; align-items:baseline; }
h1 { font-size:18px; margin:0; font-weight:600; letter-spacing:.02em; }
.sub { color:var(--muted); font-size:12px; }
main { display:grid; grid-template-columns:minmax(0,1.7fr) minmax(300px,.8fr);
       gap:18px; padding:18px 24px 28px; max-width:1500px; margin:auto; }
.card { background:var(--panel); border:1px solid var(--line); border-radius:12px; padding:14px; }
#front { width:100%; aspect-ratio:4/3; object-fit:cover; background:#0a0c10;
         border-radius:8px; display:block; }
.wrists { display:grid; grid-template-columns:1fr 1fr; gap:10px; margin-top:10px; }
.wrists img { width:100%; aspect-ratio:4/3; object-fit:cover; background:#0a0c10;
              border-radius:8px; display:block; }
.row { display:flex; gap:8px; align-items:center; flex-wrap:wrap; }
select, button { background:#11161c; color:var(--ink); border:1px solid var(--line);
                 border-radius:8px; padding:8px 10px; font:inherit; }
button { cursor:pointer; }
button.primary { background:#203a30; border-color:#376b53; color:#c9f5df; }
button:disabled { opacity:.45; cursor:not-allowed; }
.badge { display:inline-block; padding:2px 8px; border-radius:999px;
         background:#20262f; color:var(--muted); font-size:12px; }
.badge.ok { background:#173a2b; color:#9be7c4; }
.badge.run { background:#3a2d16; color:#f0c27a; }
pre { white-space:pre-wrap; word-break:break-word; color:var(--muted);
      font-size:12px; max-height:260px; overflow:auto; margin:0; }
.kv { display:grid; grid-template-columns:100px 1fr; gap:4px 10px; font-size:13px; }
.kv b { color:var(--muted); font-weight:500; }
.note { color:var(--muted); font-size:12px; margin-top:12px; }
@media (max-width: 900px) { main { grid-template-columns:1fr; } }
</style>
</head>
<body>
<header>
  <div><h1>Quanta X1 Pro · 杂活研究院排练场</h1>
       <div class="sub">MuJoCo + uni-robot-agent · D1 工具分拣 / D2 灯泡旋下 / D3 垃圾袋更换</div></div>
  <div><span id="badge" class="badge">starting</span></div>
</header>
<main>
  <section class="card">
    <img id="front" alt="front camera" src="/live/front?fps=60">
    <div class="wrists">
      <img id="left_wrist" alt="left wrist" src="/live/left_wrist?fps=60">
      <img id="right_wrist" alt="right wrist" src="/live/right_wrist?fps=60">
    </div>
    <div class="note">front 是外部场景相机；左右腕来自 URDF 相机 frame。实时画面直接渲染当前仿真状态（不是回放归档帧），所以工具执行中也能看到运动。</div>
  </section>
  <aside class="card">
    <div class="row">
      <select id="task"><option>D1</option><option>D2</option><option>D3</option></select>
      <select id="case"><option>1</option><option>2</option><option>3</option></select>
      <button id="new" class="primary">新建场景</button>
    </div>
    <div class="row" style="margin-top:10px">
      <button id="run" class="primary">运行脚本策略</button>
      <button id="stop">重建 / 停止</button>
    </div>
    <div class="kv" style="margin-top:16px">
      <b>状态</b><span id="status">—</span>
      <b>分数</b><span id="score">—</span>
      <b>成功</b><span id="success">—</span>
      <b>工具调用</b><span id="calls">0</span>
      <b>服务</b><span id="url">—</span>
    </div>
    <div style="margin-top:14px"><b style="color:var(--muted);font-weight:500">最近工具</b>
      <pre id="history">—</pre></div>
    <div class="note">脚本策略用真实 URA Session/ToolClient/Executor；不是 LLM 自主规划。LLM 模式见 README 的 `run_quanta.py`，需要 provider URL/API key。</div>
  </aside>
</main>
<script>
let lastStatus = "starting";
function setBusy(busy) {
  document.getElementById("run").disabled = busy;
  document.getElementById("new").disabled = busy;
  document.getElementById("stop").disabled = busy;
}
async function status() {
  try {
    const s = await fetch("/api/status", {cache:"no-store"}).then(r => r.json());
    lastStatus = s.status || "empty";
    const badge = document.getElementById("badge");
    badge.textContent = lastStatus;
    badge.className = "badge " + (lastStatus === "ready" || lastStatus === "done" ? "ok" :
                                  lastStatus === "running" ? "run" : "");
    document.getElementById("status").textContent = s.message || lastStatus;
    document.getElementById("score").textContent = s.score ?? "—";
    document.getElementById("success").textContent = s.success === null || s.success === undefined ? "—" : s.success;
    document.getElementById("calls").textContent = s.tool_calls ?? 0;
    document.getElementById("url").textContent = s.server_url || "—";
    document.getElementById("history").textContent =
      (s.history || []).map(h => `${h.success ? "✓" : "✗"} ${h.tool} ${JSON.stringify(h.arguments || {})}`).join("\\n") || "—";
    setBusy(lastStatus === "running" || lastStatus === "starting");
  } catch (e) { /* panel may be starting */ }
}
function restartStreams() {
  // The three <img> tags are MJPEG streams of the live simulator state, so the
  // browser repaints them by itself. A new episode owns a new environment
  // service, so the streams are re-pointed once, not on every status tick.
  const stamp = Date.now();
  for (const cam of ["front","left_wrist","right_wrist"]) {
    document.getElementById(cam).src = `/live/${cam}?fps=60&t=${stamp}`;
  }
}
document.getElementById("new").onclick = async () => {
  const task = document.getElementById("task").value;
  const c = parseInt(document.getElementById("case").value, 10);
  setBusy(true);
  await fetch(`/api/new?task=${task}&case=${c}`, {method:"POST"});
  setTimeout(restartStreams, 2500);
  setTimeout(status, 400);
};
document.getElementById("run").onclick = async () => {
  setBusy(true);
  await fetch("/api/run", {method:"POST"});
  setTimeout(status, 300);
};
document.getElementById("stop").onclick = async () => {
  const task = document.getElementById("task").value;
  const c = parseInt(document.getElementById("case").value, 10);
  setBusy(true);
  await fetch(`/api/new?task=${task}&case=${c}`, {method:"POST"});
  setTimeout(status, 400);
};
setInterval(status, 900);
status();
</script>
</body>
</html>
"""


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8890)
    parser.add_argument("--task", choices=("D1", "D2", "D3"), default="D1")
    parser.add_argument("--case", type=int, choices=(1, 2, 3), default=1)
    args = parser.parse_args()
    RUNS.mkdir(parents=True, exist_ok=True)
    new_episode(args.task, args.case)
    atexit.register(lambda: ACTIVE.close() if ACTIVE is not None else None)
    print(f"Quanta GUI: http://{args.host}:{args.port}", flush=True)
    uvicorn.run(app, host=args.host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
