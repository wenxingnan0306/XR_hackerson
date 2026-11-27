"""Serve one D1/D2/D3 rehearsal episode through the uni-robot-agent protocol.

On top of the standard environment service this adds a live MJPEG view at
``/live.mjpg`` and a small page at ``/live``.

Why it exists: the URA run console is a *recorder*. It polls archived snapshots
twice a second and only gains a frame at tool boundaries, so a 25 s ``move``
looks frozen while it is actually executing. The stream below renders the
current ``MjData`` continuously instead, which is what makes in-flight motion
visible.

The service construction is the same as ``uni_robot_agent.integrations
.simulation.serve_episode``; the only addition is the extra read-only route.
"""
from __future__ import annotations

import argparse
import collections
import json
import threading
import time
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .backend import QuantaBackend

LIVE_BACKEND: QuantaBackend | None = None

LIVE_PAGE = """<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>量子一号 · 实时画面</title>
<style>
  :root { color-scheme: dark; }
  body { margin: 0; background: #0d0f12; color: #eef2f6;
         font: 700 15px/1.6 "Microsoft YaHei UI", "PingFang SC", system-ui, sans-serif; }
  header { padding: 12px 18px; display: flex; gap: 16px; align-items: center;
           border-bottom: 1px solid #2b3037; }
  h1 { font-size: 16px; margin: 0; }
  button { color: #9fc4ea; background: #1a1f25; border: 1px solid #2b3037;
           border-radius: 8px; padding: 5px 12px; font: inherit; cursor: pointer; }
  button.on { background: #223a4e; border-color: #3c6d96; color: #cfe6fb; }
  #wrap { padding: 14px; }
  img { width: 100%; max-width: 1100px; border-radius: 10px; display: block;
        background: #05070a; }
  .stat { color: #b3bdc9; font-weight: 600; margin-left: auto; }
</style></head>
<body>
<header>
  <h1>量子一号 · 实时画面</h1>
  <button data-cam="front" class="on">front</button>
  <button data-cam="left_wrist">左腕</button>
  <button data-cam="right_wrist">右腕</button>
  <span class="stat" id="stat">连接中…</span>
</header>
<div id="wrap"><img id="view" src="/live.mjpg?camera=front" alt="实时画面"></div>
<script>
let cam = "front", frames = 0, since = performance.now();
const view = document.getElementById("view");
const stat = document.getElementById("stat");
document.querySelectorAll("button[data-cam]").forEach((b) => {
  b.onclick = () => {
    document.querySelectorAll("button[data-cam]").forEach((x) => x.classList.remove("on"));
    b.classList.add("on");
    cam = b.dataset.cam;
    view.src = "/live.mjpg?camera=" + cam + "&t=" + Date.now();
    frames = 0; since = performance.now();
  };
});
view.onload = () => {
  frames += 1;
  const now = performance.now();
  if (now - since > 1000) {
    stat.textContent = cam + " · " + Math.round(frames * 1000 / (now - since)) + " 帧/秒";
    frames = 0; since = now;
  }
};
</script>
</body></html>
"""


def parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--task", choices=("D1", "D2", "D3"), required=True)
    p.add_argument("--case", type=int, choices=(1, 2, 3), default=1)
    p.add_argument("--run-id", required=True)
    p.add_argument("--output-dir", type=Path, required=True)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=18790)
    return p


def prepare(args):
    from .backend import QuantaBackend
    from .scenes import make

    global LIVE_BACKEND
    scene = make(args.task, args.case)
    scene.reset()
    backend = QuantaBackend(scene, episode_id=args.run_id)
    LIVE_BACKEND = backend
    return backend


class CameraCache:
    """One producer per camera; every MJPEG viewer shares the newest JPEG.

    Reading a camera competes with the official client's own inference
    pipeline, so two rules apply.  First, the rate never depends on how many
    browsers are open: one thread per camera, everyone shares its latest frame.
    Second, when the SDK offers a pushed video stream we consume that instead
    of issuing unary reads, because one subscription costs far less on the
    robot than hundreds of round trips per second.  Without a stream we fall
    back to paced polling.  Either way the camera parks itself a few seconds
    after the last viewer leaves.
    """

    def __init__(self, render, *, fps=8, idle_s=4.0, stream_factory=None):
        self.render = render
        self.stream_factory = stream_factory
        self.interval = 1.0 / max(1, min(int(fps), 60))
        self.idle_s = idle_s
        self.lock = threading.Condition()
        self.frames = {}
        self.subscribers = {}
        self.threads = {}
        self.closed = False
        self.mode = {}
        self.rate = {}
        self.prefer_poll = {}

    def subscribe(self, camera, *, poll=False):
        with self.lock:
            self.subscribers[camera] = self.subscribers.get(camera, 0) + 1
            if poll:
                self.prefer_poll[camera] = True
            self.ensure_locked(camera)
            self.lock.notify_all()

    def ensure(self, camera):
        with self.lock:
            self.ensure_locked(camera)

    def ensure_locked(self, camera):
        if self.closed:
            return
        if camera not in self.threads or not self.threads[camera].is_alive():
            thread = threading.Thread(target=self._run, args=(camera,),
                                      name=f"camera-{camera}", daemon=True)
            self.threads[camera] = thread
            thread.start()

    def unsubscribe(self, camera):
        with self.lock:
            if camera in self.subscribers:
                self.subscribers[camera] = max(0, self.subscribers[camera] - 1)
            self.lock.notify_all()

    def latest(self, camera):
        with self.lock:
            return self.frames.get(camera)

    def _watched(self, camera):
        with self.lock:
            return not self.closed and self.subscribers.get(camera, 0) > 0

    def _wait_for_viewer(self, camera):
        with self.lock:
            while not self.closed and self.subscribers.get(camera, 0) <= 0:
                if not self.lock.wait(self.idle_s):
                    self.threads.pop(camera, None)
                    return False
                if self.subscribers.get(camera, 0) <= 0:
                    self.threads.pop(camera, None)
                    return False
        return not self.closed

    def _store(self, camera, payload):
        with self.lock:
            self.frames[camera] = payload
            now = time.perf_counter()
            previous = self.rate.get(camera, (0.0, 0.0))
            gap = now - previous[0]
            if 0 < gap < 1.0:
                self.rate[camera] = (now, 0.8 * previous[1] + 0.2 / gap)
            else:
                self.rate[camera] = (now, previous[1])
            self.lock.notify_all()

    def _run(self, camera):
        if self.stream_factory is not None and not self.prefer_poll.get(camera):
            self.mode[camera] = "stream"
            last_store = 0.0
            while self._watched(camera) or self._wait_for_viewer(camera):
                try:
                    stream = self.stream_factory(camera)
                except Exception:  # noqa: BLE001 - fall back to polling
                    stream = None
                if stream is None:
                    break
                try:
                    received = False
                    for payload in stream:
                        if self.closed:
                            return
                        if not self._watched(camera) and not self._wait_for_viewer(camera):
                            return
                        if not payload:
                            continue
                        received = True
                        if self.prefer_poll.get(camera):
                            break
                        # The robot pushes at the sensor rate (~100-230 Hz). Keep
                        # only what the page can show, so we do not hold or
                        # re-encode frames nobody will ever see.
                        now = time.perf_counter()
                        if now - last_store < self.interval:
                            continue
                        last_store = now
                        self._store(camera, payload)
                    if not received:
                        time.sleep(0.2)
                except Exception:  # noqa: BLE001 - stream ended or robot restarted
                    time.sleep(0.2)
            with self.lock:
                self.threads.pop(camera, None)
            return
        self.mode[camera] = "poll"
        last = 0.0
        while True:
            if not self._wait_for_viewer(camera):
                return
            wait = self.interval - (time.perf_counter() - last)
            if wait > 0:
                time.sleep(wait)
            try:
                payload = self.render(camera)
            except Exception:  # noqa: BLE001 - a missed frame must not kill the stream
                time.sleep(0.3)
                continue
            last = time.perf_counter()
            if payload:
                self._store(camera, payload)

    def close(self):
        with self.lock:
            self.closed = True
            self.lock.notify_all()


def _stream_cached(cache, camera, viewer_fps, poll=False):
    """Yield the shared frame; never triggers extra SDK reads."""
    interval = 1.0 / max(1, min(int(viewer_fps), 30))
    cache.subscribe(camera, poll=poll)
    try:
        previous = None
        while True:
            cache.ensure(camera)
            payload = cache.latest(camera)
            if payload is not None and payload is not previous:
                previous = payload
                yield (b"--frame\r\nContent-Type: image/jpeg\r\n"
                       b"Cache-Control: no-store\r\n\r\n" + payload + b"\r\n")
            time.sleep(interval)
    finally:
        cache.unsubscribe(camera)


class JointSampler:
    """Stream arm joint states while somebody is watching.

    The robot publishes joint states in bursts (~200 Hz), so a single
    subscription per arm gives high-rate data with far less load than polling:
    no per-sample round trip, nothing queued behind us, and the aggregator only
    stores the configured rate.  It runs only while a viewer has touched it and
    parks itself after a few idle seconds.

    Unary polling remains as a fallback for SDK builds that expose no stream;
    that path adapts to measured latency so a busy controller is never asked
    more often than it can answer.  Samples use short keys and rounded floats.
    """

    def __init__(self, backend, hz=30.0, window_s=600.0, idle_s=6.0):
        self.backend = backend
        self.hz = max(1.0, min(float(hz), 100.0))
        self.interval = 1.0 / self.hz
        self.idle_s = idle_s
        self.lock = threading.Condition()
        self.samples = collections.deque(maxlen=int(window_s * self.hz) + 16)
        self.seq = 0
        self.last_touch = 0.0
        self.thread = None
        self.closed = False
        self.missed = 0
        self.last_call_s = 0.0
        self.ema_call_s = 0.0
        self.backoff = 1.0
        self.paused = False
        self.stream_hz = 0.0
        self.mode = "idle"
        self._stop = threading.Event()
        self._latest = {}
        self._stream_counts = {}
        self._grippers = {}
        self._readers = []

    def pause(self, paused=True):
        with self.lock:
            self.paused = bool(paused)
            self._stop.set()
            self.lock.notify_all()

    def touch(self):
        with self.lock:
            self.last_touch = time.monotonic()
            if not self.closed and (self.thread is None or not self.thread.is_alive()):
                self._stop.clear()
                self.thread = threading.Thread(target=self._run, name="joint-sampler",
                                               daemon=True)
                self.thread.start()

    def latest(self):
        with self.lock:
            return dict(self.samples[-1]) if self.samples else None

    @property
    def measured_hz(self):
        with self.lock:
            if len(self.samples) < 2:
                return 0.0
            span = self.samples[-1]["t"] - self.samples[0]["t"]
        return round((len(self.samples) - 1) / span, 1) if span > 0 else 0.0

    def since(self, cursor=0, limit=4096):
        with self.lock:
            if not self.samples:
                return []
            newest = self.samples[-1]["s"]
            if cursor <= 0 or cursor > newest + 1:
                cursor = max(0, newest - limit)
            result = [sample for sample in self.samples if sample["s"] > cursor][-limit:]
        return result

    @staticmethod
    def _entry(states):
        return {
            "p": [round(float(x), 4) for x in getattr(states, "position", []) or []],
            "v": [round(float(x), 3) for x in getattr(states, "velocity", []) or []],
            "e": [round(float(x), 3) for x in getattr(states, "effort", []) or []],
        }

    def _gripper(self, side, entry):
        gripper = getattr(self.backend.robot, f"{side}_gripper", None)
        if gripper is None:
            return
        try:
            entry["g"] = round(float(getattr(gripper.get_position(timeout=1),
                                             "position", 0.0)), 4)
        except Exception:  # noqa: BLE001 - gripper feedback is optional
            pass

    # -- streaming path ---------------------------------------------------
    def _read_stream(self, side):
        """Consume one arm's pushed joint states until paused or idle."""
        arm = getattr(self.backend.robot, f"{side}_arm", None)
        if arm is None or not hasattr(arm, "get_joint_states_stream"):
            return
        short = "L" if side == "left" else "R"
        while not self._stop.is_set():
            try:
                for states in arm.get_joint_states_stream(timeout=1):
                    if self._stop.is_set():
                        return
                    now = time.perf_counter()
                    with self.lock:
                        # Store the raw message; conversion happens once per
                        # emitted sample instead of on every pushed frame.
                        self._latest[short] = (now, states)
                        self._stream_counts[short] = self._stream_counts.get(short, 0) + 1
            except Exception:  # noqa: BLE001 - stream ended or robot restarted
                if self._stop.is_set():
                    return
                self.missed += 1
                time.sleep(0.5)

    def _grip_loop(self):
        """Gripper feedback at 1 Hz on its own thread, so it never stalls samples."""
        while not self._stop.wait(1.0):
            for short, side in (("L", "left"), ("R", "right")):
                entry = {}
                self._gripper(side, entry)
                if "g" in entry:
                    with self.lock:
                        self._grippers[short] = entry["g"]

    def _run_streams(self):
        self.mode = "stream"
        window_start = time.perf_counter()
        window_counts = dict(self._stream_counts)
        for side in ("left", "right"):
            reader = threading.Thread(target=self._read_stream, args=(side,),
                                      name=f"joint-stream-{side}", daemon=True)
            reader.start()
            self._readers.append(reader)
        grip = threading.Thread(target=self._grip_loop, name="joint-gripper", daemon=True)
        grip.start()
        try:
            while not self._stop.wait(self.interval):
                with self.lock:
                    if self.closed or self.paused or \
                            time.monotonic() - self.last_touch > self.idle_s:
                        return
                    snapshots = dict(self._latest)
                    counts = dict(self._stream_counts)
                    grippers = dict(self._grippers)
                now = time.perf_counter()
                if now - window_start >= 1.0:
                    frames = sum(counts.values()) - sum(window_counts.values())
                    self.stream_hz = round(frames / (now - window_start), 1)
                    window_start, window_counts = now, counts
                sample = {"t": round(time.time(), 3)}
                for short, side in (("L", "left"), ("R", "right")):
                    snapshot = snapshots.get(short)
                    if snapshot is None or snapshot[1] is None:
                        continue
                    entry = self._entry(snapshot[1])
                    if short in grippers:
                        entry["g"] = grippers[short]
                    sample[short] = entry
                if len(sample) == 1:
                    continue
                with self.lock:
                    self.seq += 1
                    sample["s"] = self.seq
                    self.samples.append(sample)
                    self.lock.notify_all()
        finally:
            self._stop.set()
            for reader in self._readers:
                reader.join(1.5)
            grip.join(1.5)
            self._readers = []

    # -- unary fallback ---------------------------------------------------
    def _sample(self):
        arms = {}
        for side, short in (("left", "L"), ("right", "R")):
            arm = getattr(self.backend.robot, f"{side}_arm", None)
            if arm is None:
                continue
            try:
                entry = self._entry(arm.get_joint_states(timeout=1))
            except Exception:  # noqa: BLE001 - one missed poll is not fatal
                self.missed += 1
                return None
            self._gripper(side, entry)
            arms[short] = entry
        if not arms:
            return None
        return {"t": round(time.time(), 3), **arms}

    def _run_unary(self):
        self.mode = "poll"
        while not self._stop.is_set():
            with self.lock:
                if self.closed or time.monotonic() - self.last_touch > self.idle_s:
                    return
                paused = self.paused
            if paused:
                time.sleep(min(self.interval, 0.2))
                continue
            started = time.perf_counter()
            sample = self._sample()
            call_s = time.perf_counter() - started
            with self.lock:
                self.last_call_s = call_s
                self.ema_call_s = (call_s if self.ema_call_s <= 0
                                   else 0.8 * self.ema_call_s + 0.2 * call_s)
                ema = self.ema_call_s
            if sample is not None:
                self.backoff = 1.0
                with self.lock:
                    self.seq += 1
                    sample["s"] = self.seq
                    self.samples.append(sample)
                    self.lock.notify_all()
                delay = max(self.interval, ema * 1.5)
            else:
                self.backoff = min(self.backoff * 2, 16.0)
                delay = min(1.0, max(self.interval, ema) * self.backoff)
            self._stop.wait(delay)

    def _run(self):
        try:
            robot = getattr(self.backend, "robot", None)
            arms = [getattr(robot, f"{side}_arm", None) for side in ("left", "right")]
            if arms and all(arm is not None and hasattr(arm, "get_joint_states_stream")
                            for arm in arms):
                self._run_streams()
            else:
                self._run_unary()
        finally:
            with self.lock:
                self.thread = None
                self.mode = "idle"
                self.stream_hz = 0.0
            self._stop.set()

    def close(self):
        with self.lock:
            self.closed = True
            self._stop.set()
            self.lock.notify_all()


def mount_live_routes(app, *, render_frame=None, render_depth=None, page=LIVE_PAGE,
                      fps=4, telemetry=None, joint_sampler=None,
                      camera_stream=None) -> None:
    """Add the read-only live view to an already built environment app."""
    from fastapi import Response
    from fastapi.responses import HTMLResponse, StreamingResponse

    live_cache = CameraCache(render_frame or (lambda camera: LIVE_BACKEND.render_live(camera)),
                             fps=fps, stream_factory=camera_stream)
    depth_cache = (CameraCache(render_depth, fps=max(1, fps // 2))
                   if render_depth is not None else None)
    telemetry_lock = threading.Lock()
    telemetry_cache = {"time": 0.0, "value": None}

    @app.get("/telemetry")
    def live_telemetry():
        if telemetry is None:
            return {"available": False}
        with telemetry_lock:
            if time.time() - telemetry_cache["time"] < 1.0:
                return telemetry_cache["value"]
        try:
            value = telemetry()
        except Exception as error:  # noqa: BLE001
            value = {"available": False, "error": f"{type(error).__name__}: {error}"}
        value["available"] = True
        with telemetry_lock:
            telemetry_cache.update(time=time.time(), value=value)
        return value

    @app.get("/telemetry/joints")
    def live_joint_samples(since: int = 0, limit: int = 4096):
        if joint_sampler is None:
            return {"available": False, "hz": 0, "samples": []}
        joint_sampler.touch()
        samples = joint_sampler.since(since, limit=max(1, min(int(limit), 8192)))
        return {"available": True, "hz": joint_sampler.measured_hz or joint_sampler.hz,
                "configured_hz": joint_sampler.hz,
                "call_ms": round(joint_sampler.last_call_s * 1000, 1),
                "ema_call_ms": round(joint_sampler.ema_call_s * 1000, 1),
                "mode": joint_sampler.mode,
                "stream_hz": round(joint_sampler.stream_hz, 1),
                "paused": joint_sampler.paused,
                "seq": joint_sampler.seq, "missed": joint_sampler.missed,
                "samples": samples}

    @app.post("/telemetry/pause")
    def pause_joint_sampler(paused: bool = True):
        if joint_sampler is None:
            return {"available": False}
        joint_sampler.pause(paused)
        return {"available": True, "paused": joint_sampler.paused}

    @app.get("/live", response_class=HTMLResponse)
    def live_page() -> str:
        return page

    @app.get("/live/stats")
    def live_stats():
        with live_cache.lock:
            return {"fps": round(1 / live_cache.interval, 1),
                    "subscribers": dict(live_cache.subscribers),
                    "mode": dict(live_cache.mode),
                    "measured_hz": {name: round(value[1], 1)
                                    for name, value in live_cache.rate.items()},
                    "depth": bool(depth_cache)}

    @app.get("/depth.jpg")
    def depth_frame(camera: str = "front"):
        if depth_cache is None:
            return HTMLResponse("depth unavailable", status_code=404)
        payload = depth_cache.latest(camera)
        if payload is None:
            depth_cache.subscribe(camera)
            try:
                deadline = time.monotonic() + 6
                while payload is None and time.monotonic() < deadline:
                    time.sleep(0.2)
                    payload = depth_cache.latest(camera)
            finally:
                depth_cache.unsubscribe(camera)
        if payload is None:
            return HTMLResponse("depth unavailable", status_code=404)
        return Response(content=payload, media_type="image/jpeg",
                        headers={"Cache-Control": "no-store"})

    @app.get("/depth.mjpg")
    def depth_stream(camera: str = "front", fps: int = 5):
        if depth_cache is None:
            return HTMLResponse("depth unavailable", status_code=404)
        return StreamingResponse(_stream_cached(depth_cache, camera, min(fps, 10)),
                                 media_type="multipart/x-mixed-replace; boundary=frame",
                                 headers={"Cache-Control": "no-store"})

    @app.get("/live.mjpg")
    def live_stream(camera: str = "front", fps: int = 24, mode: str = "stream"):
        if camera not in ("front", "left_wrist", "right_wrist"):
            return HTMLResponse("unknown camera", status_code=400)
        return StreamingResponse(_stream_cached(live_cache, camera, min(fps, 30),
                                                poll=(mode == "poll")),
                                 media_type="multipart/x-mixed-replace; boundary=frame",
                                 headers={"Cache-Control": "no-store"})

    return app


def serve_live(factory, args, integration, *, real_camera_page=None, read_only=False) -> None:
    """``serve_episode`` plus the live view route."""
    from uni_robot_agent.artifacts.store import ArtifactStore
    from uni_robot_agent.services.environment.contracts import EpisodeInfo
    from uni_robot_agent.services.environment.owner import OwnedAdapter
    from uni_robot_agent.services.environment.routes import build_router
    from uni_robot_agent.services.environment.service import EnvironmentService
    from uni_robot_agent.services.hosting import create_app, serve

    output = args.output_dir.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / "config.json").write_text(json.dumps(vars(args), default=str, indent=2) + "\n")
    adapter = OwnedAdapter(factory)
    artifacts = service = None
    try:
        instruction, metadata = adapter.episode_identity()
        artifacts = ArtifactStore(output / "artifacts")
        info = EpisodeInfo(episode_id=args.run_id, task=instruction, integration=integration,
                           environment=adapter.description, metadata=metadata,
                           capabilities=["published_observations"] if read_only else
                           ["pose", "published_observations"])
        service = EnvironmentService(adapter, info, artifacts)
        service.initialize()
        app = create_app(build_router(service))
        if real_camera_page is None:
            mount_live_routes(app)
        else:
            backend = getattr(adapter, "backend", None)
            mount_live_routes(app, render_frame=adapter.render_live,
                              render_depth=getattr(adapter, "render_depth", None),
                              page=real_camera_page, fps=24,
                              telemetry=getattr(adapter, "telemetry", None),
                              joint_sampler=getattr(backend, "joint_sampler", None),
                              camera_stream=getattr(adapter, "camera_stream", None))
        print(f"Live view: http://127.0.0.1:{args.port}/live", flush=True)
        serve(app, host=args.host, port=args.port)
    finally:
        if service is not None:
            service.close()
        else:
            try:
                adapter.close()
            finally:
                if artifacts is not None:
                    artifacts.close()


def main() -> None:
    args = parser().parse_args()
    serve_live(lambda: prepare(args), args, "quanta_sim")


if __name__ == "__main__":
    main()
