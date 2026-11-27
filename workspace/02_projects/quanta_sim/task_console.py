"""Local task entrypoint with native URA monitoring and test-only steering."""
from __future__ import annotations

import argparse
import asyncio
import base64
import collections
import gzip
import hashlib
import json
import os
import re
import shlex
import subprocess
import sys
import time
import uuid
from pathlib import Path
from threading import RLock, Thread
from urllib.parse import urlsplit
import httpx
from fastapi import FastAPI, HTTPException, Request, Response
from fastapi.responses import FileResponse, StreamingResponse
from pydantic import BaseModel, Field, SecretStr
from typing import Literal

from uni_robot_agent.services.hosting import HttpServer
from uni_robot_agent.ui.web.server import Collection, create_monitor_app, discover

HERE = Path(__file__).resolve().parent
CAMERAS = ("front", "left_wrist", "right_wrist")

# One place for everything provider-specific: the planner proxy forwards the
# Responses payload verbatim, so only the base URL, key and default model change.
PROVIDERS = {
    "deepseek": {
        "label": "DeepSeek",
        "base_url": "https://api.deepseek.com/v1",
        "default_model": "deepseek-flash",
        "efforts": ("none", "minimal", "low", "medium", "high", "xhigh", "max"),
    },
    "openai": {
        "label": "OpenAI (ChatGPT)",
        "base_url": "https://api.openai.com/v1",
        "default_model": "gpt-5",
        # The Responses API accepts these four; wider values are clamped.
        "efforts": ("minimal", "low", "medium", "high"),
    },
}


def normalize_effort(provider, effort):
    allowed = PROVIDERS[provider]["efforts"]
    if effort in allowed:
        return effort
    order = ("none", "minimal", "low", "medium", "high", "xhigh", "max")
    target = order.index(effort) if effort in order else order.index("low")
    best = min(allowed, key=lambda name: abs(order.index(name) - target))
    return best


class TaskRequest(BaseModel):
    instruction: str = Field(min_length=1)
    mode: Literal["test", "final"]
    skill_writing: bool = False
    provider: Literal["deepseek", "openai"] = "deepseek"
    reasoning_effort: Literal["none", "minimal", "low", "medium", "high", "xhigh", "max"] = "low"
    max_turns: int = Field(default=32, ge=1, le=200)
    model: str | None = Field(default=None, max_length=120)
    planner: SecretStr | None = None
    deepseek: SecretStr | None = None
    wallx: SecretStr | None = None
    robot_password: SecretStr | None = None


class SteerRequest(BaseModel):
    instruction: str = Field(min_length=1)


class RunCollection(Collection):
    def __init__(self, root):
        super().__init__([])
        self.root = root
        self.lock = RLock()

    def refresh(self):
        from uni_robot_agent.ui.web.reader import RunReader

        for directory in discover([self.root]):
            key = hashlib.sha256(str(directory.resolve()).encode()).hexdigest()[:16]
            if key not in self.readers:
                self.readers[key] = RunReader(directory)

    def reader(self, run_id):
        with self.lock:
            if run_id not in self.readers:
                self.refresh()
            return super().reader(run_id)

    def overview(self):
        with self.lock:
            self.refresh()
            return super().overview()


def agent_command(port, path, root, directory, mode, skill_writing, options=None,
                  provider="deepseek", model=None, effort=None):
    """Build the agent CLI so model settings are testable without SSH."""
    provider = provider or "deepseek"
    model = model or (options.model if options and getattr(options, "model", None)
                      else PROVIDERS[provider]["default_model"])
    effort = effort or (options.reasoning_effort if options else "low")
    cli = [sys.executable, "-B", str(HERE / "official_agent.py"), "--client-path", path,
           "--port", str(port), "--monitor-port", "0", "--output", str(root),
           "--control-directory", str(directory), "--mode", mode,
           "--reasoning-effort", effort,
           "--max-turns", str(options.max_turns if options else 32),
           "--model", model,
           "--planner-base-url", PROVIDERS[provider]["base_url"],
           "--provider", provider]
    if skill_writing:
        cli.append("--skill-writing")
    return cli


class Tasks:
    def __init__(self, root, host, relay_base, known_hosts, live_url=None, client_container=None,
                 live_base=None, observe_url=None):
        self.root, self.host, self.relay_base = root, host, relay_base.rstrip("/")
        self.known_hosts = known_hosts
        self.live_url = live_url
        self.live_base = live_base.rstrip("/") if live_base else None
        self.observe_url = observe_url.rstrip("/") if observe_url else None
        self.client_container = client_container
        self.lock = RLock()
        self.current = None
        self.credentials = {}
        self.process = None
        self.stopping = False
        self._wallx_cache = (None, -1)
        self._telemetry_cache = (0.0, None)
        self._telemetry_samples = collections.deque(maxlen=900)
        self.root.mkdir(parents=True, exist_ok=True)

    def state(self):
        with self.lock:
            result = dict(self.current) if self.current else {
                "status": "idle", "configured": bool(self.credentials)}
            result["configured"] = bool(self.credentials)
            if self.live_url:
                result["live_url"] = self.live_url
            if self.live_base:
                result["live_base"] = self.live_base
            if self.current is None:
                return result
            control = self.directory
            route_file = control / "native_run.txt"
            if route_file.exists():
                native = route_file.read_text(encoding="utf-8").strip()
                if native:
                    result["run_url"] = "/#run/" + hashlib.sha256(native.encode()).hexdigest()[:16]
            live = control / "live" / "state.json"
            if live.exists():
                try:
                    summary = json.loads(live.read_text(encoding="utf-8"))
                except ValueError:
                    summary = None
                if isinstance(summary, dict):
                    result["live"] = summary
            front = control / "live" / "front.jpg"
            if front.exists():
                result["has_frames"] = True
                try:
                    result["frame_age"] = round(max(0.0, time.time() - front.stat().st_mtime), 1)
                except OSError:
                    pass
            calls = control / "wallx" / "calls.jsonl"
            if calls.exists():
                try:
                    stamp = (calls.stat().st_mtime_ns, calls.stat().st_size)
                except OSError:
                    stamp = (None, -1)
                if stamp != self._wallx_cache[0]:
                    try:
                        with calls.open(encoding="utf-8") as handle:
                            count = sum(1 for line in handle if line.strip())
                    except OSError:
                        count = 0
                    self._wallx_cache = (stamp, count)
                result["wallx_calls"] = self._wallx_cache[1]
            return result

    @property
    def directory(self):
        with self.lock:
            current = self.current
        if current is None:
            raise HTTPException(404, "没有任务")
        return self.root / "control" / current["id"]

    def live_frame(self, camera):
        if camera not in CAMERAS:
            raise HTTPException(404, "未知相机")
        try:
            path = self.directory / "live" / f"{camera}.jpg"
        except HTTPException:
            return None
        try:
            return path.read_bytes()
        except OSError:
            return None

    def wallx_entries(self, limit=60):
        try:
            directory = self.directory
        except HTTPException:
            return []
        path = directory / "wallx" / "calls.jsonl"
        if not path.exists():
            return []
        entries = []
        for line in path.read_text(encoding="utf-8").splitlines()[-limit:]:
            try:
                record = json.loads(line)
            except ValueError:
                continue
            index = record.get("index")
            for camera, meta in (record.get("images") or {}).items():
                if isinstance(meta, dict) and meta.get("file"):
                    meta["url"] = f"/api/task/wallx/{index}/{camera}.jpg"
            entries.append(record)
        return list(reversed(entries))

    def wallx_image(self, index, camera):
        if camera not in CAMERAS or not str(index).isdigit():
            raise HTTPException(404, "未知数据")
        try:
            path = self.directory / "wallx" / f"{int(index):05d}" / f"{camera}.jpg"
        except HTTPException:
            raise HTTPException(404, "没有任务")
        try:
            return path.read_bytes()
        except OSError:
            raise HTTPException(404, "没有该帧")

    def camera_calibration(self):
        """Camera intrinsics collected once from the robot when the task started."""
        with self.lock:
            has_task = self.current is not None
        if not has_task:
            return {"available": False, "reason": "没有任务"}
        try:
            directory = self.directory
        except HTTPException:
            return {"available": False, "reason": "没有任务"}
        path = directory / "calibration.json"
        if not path.exists():
            return {"available": False,
                    "reason": "官方 EX001 同步接口只传压缩 RGB JPEG，不带内参；"
                              "控制台会在任务启动时尝试从机端 calibration 目录读取"}
        try:
            return json.loads(path.read_text(encoding="utf-8"))
        except ValueError:
            return {"available": False, "reason": "calibration.json 无法解析"}

    def telemetry(self):
        """Task-loop joint samples plus optional SDK system telemetry."""
        with self.lock:
            has_task = self.current is not None
        history = []
        live = None
        if has_task:
            try:
                directory = self.directory
            except HTTPException:
                directory = None
            if directory is not None:
                state_file = directory / "live" / "state.json"
                if state_file.exists():
                    try:
                        live = json.loads(state_file.read_text(encoding="utf-8"))
                    except ValueError:
                        live = None
                log = directory / "live" / "history.jsonl"
                if log.exists():
                    try:
                        lines = log.read_text(encoding="utf-8").splitlines()[-240:]
                    except OSError:
                        lines = []
                    for line in lines:
                        try:
                            history.append(json.loads(line))
                        except ValueError:
                            continue
        system = None
        if self.observe_url:
            with self.lock:
                stamp, cached = self._telemetry_cache
            if time.time() - stamp > 1.0:
                fetched = None
                try:
                    response = httpx.get(self.observe_url + "/telemetry", timeout=3,
                                         trust_env=False)
                    fetched = response.json() if response.status_code == 200 else None
                except (httpx.HTTPError, ValueError):
                    fetched = None
                cached = fetched
                with self.lock:
                    self._telemetry_cache = (time.time(), cached)
                    if isinstance(fetched, dict) and fetched.get("arms"):
                        sample = {"t": time.time(), "arms": {}}
                        for side, entry in fetched["arms"].items():
                            if not isinstance(entry, dict) or "error" in entry:
                                continue
                            sample["arms"][side] = {
                                key: entry.get(key) for key in ("position", "velocity", "effort")}
                            if entry.get("gripper_raw") is not None:
                                sample["arms"][side]["gripper_raw"] = entry["gripper_raw"]
                        if sample["arms"]:
                            sample["system"] = fetched.get("system")
                            self._telemetry_samples.append(sample)
            system = cached
        with self.lock:
            samples = list(self._telemetry_samples)
        return {"task": live, "history": history, "samples": samples, "system": system,
                "calibration": self.camera_calibration(),
                "observe": self.observe_url is not None}

    def joint_samples(self, since=0, limit=4096):
        """Incremental high-rate joint samples from the observe service."""
        if not self.observe_url:
            return {"available": False, "hz": 0, "samples": []}
        try:
            response = httpx.get(self.observe_url + "/telemetry/joints",
                                 params={"since": int(since), "limit": int(limit)},
                                 timeout=3, trust_env=False)
            if response.status_code == 200:
                return response.json()
        except (httpx.HTTPError, ValueError):
            pass
        return {"available": False, "hz": 0, "samples": []}

    def pause_joints(self, paused):
        if not self.observe_url:
            return {"available": False}
        try:
            response = httpx.post(self.observe_url + "/telemetry/pause",
                                  params={"paused": "true" if paused else "false"},
                                  timeout=3, trust_env=False)
            if response.status_code == 200:
                return response.json()
        except (httpx.HTTPError, ValueError):
            pass
        return {"available": False}

    def start(self, args):
        task = args.instruction.strip()
        if not task:
            raise HTTPException(422, "请输入任务指令")
        provider = args.provider
        model = (args.model or PROVIDERS[provider]["default_model"]).strip()
        effort = normalize_effort(provider, args.reasoning_effort)
        with self.lock:
            if self.current and self.current["status"] in {"starting", "running", "stopping"}:
                raise HTTPException(409, "已有任务在运行")
            proposed = dict(self.credentials)
            keys = dict(proposed.get("planner_keys") or {})
            supplied = getattr(args, "planner", None)
            if supplied is not None and supplied.get_secret_value():
                keys[provider] = supplied.get_secret_value()
            legacy = getattr(args, "deepseek", None)
            if legacy is not None and legacy.get_secret_value() and not keys.get(provider):
                keys[provider] = legacy.get_secret_value()
            for field in ("wallx", "robot_password"):
                value = getattr(args, field)
                if value is not None and value.get_secret_value():
                    proposed[field] = value.get_secret_value()
            proposed["planner_keys"] = keys
            if any(not proposed.get(name) for name in ("wallx", "robot_password")):
                raise HTTPException(422, "首次启动需填写 WALL-X 和机器人 SSH 凭证")
            if not keys.get(provider):
                raise HTTPException(422, f"请填写 {PROVIDERS[provider]['label']} API Key")
            self.credentials = proposed
            self.current = {"id": uuid.uuid4().hex, "status": "starting", "mode": args.mode,
                            "instruction": task, "started_at": time.time(),
                            "provider": provider, "reasoning_effort": effort,
                            "requested_effort": args.reasoning_effort,
                            "max_turns": args.max_turns, "model": model}
            self.stopping = False
            directory = self.directory
            directory.mkdir(parents=True)
            Thread(target=self._run, args=(directory, task, args.mode, args.skill_writing,
                                           proposed, args, provider, model, effort),
                   daemon=True).start()
            return self.state()

    def stop(self):
        with self.lock:
            if self.current is None or self.current["status"] not in {"starting", "running"}:
                raise HTTPException(409, "没有运行中的任务")
            self.stopping = True
            self.current["status"] = "stopping"
            process = self.process
        if process is not None:
            process.terminate()
        return self.state()

    def steer(self, instruction):
        with self.lock:
            if self.current is None or self.current["status"] != "running":
                raise HTTPException(409, "没有运行中的任务")
            if self.current["mode"] != "test":
                raise HTTPException(409, "终测版只接收开场指令")
            if not instruction.strip():
                raise HTTPException(422, "请输入补充指令")
            record = json.dumps(instruction.strip(), ensure_ascii=False) + "\n"
            with (self.directory / "operator.jsonl").open("a", encoding="utf-8") as output:
                output.write(record)

    def _client_container(self, client, directory):
        """Find the running EX001 client container; the name varies by image."""
        allowed = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")
        if self.client_container:
            if not allowed.match(self.client_container):
                raise ValueError("Invalid configured EX001 client container name")
            return self.client_container
        _, stdout, _ = client.exec_command("docker ps --format '{{.Names}}'", timeout=20)
        listing = stdout.read().decode("utf-8", "replace").split()
        with (directory / "client.log").open("a", encoding="utf-8") as log:
            log.write("running containers: " + " ".join(listing) + "\n")
        preferred = ("ex001_client-robot_client-1", "desktop_client-robot_client-1",
                     "desktop-robot_client-1", "ex001-robot_client-1")
        for name in preferred:
            if name in listing and allowed.match(name):
                return name
        candidates = [name for name in listing if allowed.match(name)
                      and "robot" in name and "client" in name]
        if len(candidates) == 1:
            return candidates[0]
        raise RuntimeError("Cannot identify the EX001 client container; running: "
                           + (", ".join(listing) or "<none>"))

    def _collect_calibration(self, client, container, directory):
        """Read camera intrinsics from the robot's calibration directory, once.

        The EX001 sync protocol carries no intrinsics, so the only honest source
        is the calibration files that ship with the client container.  Missing
        files are reported, never guessed.
        """
        import re as _re
        result = {"available": False, "files": [], "cameras": {},
                  "source": f"{container}:/opt/xr/config/calibration"}
        base = "/opt/xr/config/calibration"
        try:
            _, stdout, _ = client.exec_command(
                f"docker exec {container} sh -lc 'ls -1 {base} 2>/dev/null'", timeout=20)
            names = [line.strip() for line in stdout.read().decode("utf-8", "replace").split()
                     if line.strip() and "/" not in line]
        except Exception as error:  # noqa: BLE001
            result["reason"] = f"{type(error).__name__}: {error}"
            return result
        if not names:
            result["reason"] = "机端没有可读的 calibration 目录（EX001 同步接口本身也不传内参）"
            return result
        pattern = {key: _re.compile(rf"^\s*{key}\s*:\s*([-\d.eE+]+)", _re.M)
                   for key in ("fx", "fy", "cx", "cy")}
        for name in names[:12]:
            try:
                _, stdout, _ = client.exec_command(
                    f"docker exec {container} sh -lc 'cat {base}/{name} 2>/dev/null'", timeout=20)
                text = stdout.read().decode("utf-8", "replace")
            except Exception:  # noqa: BLE001
                continue
            result["files"].append({"name": name, "bytes": len(text)})
            numbers = {key: (float(match.group(1)) if (match := find.search(text)) else None)
                       for key, find in pattern.items()}
            if numbers["fx"] and numbers["fy"]:
                stem = name.rsplit(".", 1)[0]
                result["cameras"][stem] = numbers
                result["available"] = True
        with (directory / "calibration.json").open("w", encoding="utf-8") as handle:
            json.dump(result, handle, ensure_ascii=False, indent=2)
        return result

    def _run(self, directory, task, mode, skill_writing, credentials, options=None,
             provider="deepseek", model=None, effort=None):
        client = None
        process = None
        channel = None
        final_status = {"status": "completed"}
        try:
            import paramiko

            client = paramiko.SSHClient()
            client.load_host_keys(self.known_hosts)
            client.connect(self.host, username="xr", password=credentials["robot_password"],
                           allow_agent=False, look_for_keys=False, timeout=8, banner_timeout=8, auth_timeout=8)
            with self.lock:
                if self.stopping:
                    raise RuntimeError("Task stopped by the operator")
            port = urlsplit(self.relay_base).port
            path = "/agent-" + directory.name
            cli = agent_command(port, path, self.root, directory, mode, skill_writing, options,
                                provider=provider, model=model, effort=effort)
            with (directory / "runner.log").open("wb") as logs:
                process = subprocess.Popen(cli, stdin=subprocess.PIPE, stdout=logs, stderr=subprocess.STDOUT)
                with self.lock:
                    self.process = process
                    if self.stopping:
                        process.terminate()
                process.stdin.write(json.dumps({
                    "instruction": task,
                    "wallx": credentials["wallx"],
                    "planner": (credentials.get("planner_keys") or {}).get(provider, ""),
                    "provider": provider,
                    "model": model or "",
                    "reasoning_effort": effort or "",
                }, ensure_ascii=False).encode("utf-8"))
                process.stdin.close()
                health = f"http://127.0.0.1:{port}/healthz"
                with httpx.Client(timeout=1, trust_env=False) as http:
                    deadline = time.monotonic() + 20
                    while time.monotonic() < deadline and process.poll() is None:
                        try:
                            if http.get(health).status_code == 200:
                                break
                        except httpx.RequestError:
                            pass
                        time.sleep(0.2)
                    else:
                        raise RuntimeError("Agent relay did not start")

                script = base64.b64encode((HERE / "official_client_supervisor.py").read_bytes()).decode("ascii")
                relay = shlex.quote(self.relay_base + path)
                container = self._client_container(client, directory)
                try:
                    self._collect_calibration(client, container, directory)
                except Exception as error:  # noqa: BLE001 - telemetry is optional
                    with (directory / "client.log").open("a", encoding="utf-8") as log:
                        log.write(f"calibration unavailable: {type(error).__name__}: {error}\n")
                command = (f"printf %s {script} | base64 -d | docker exec -i {container} "
                           f"python3 -B - --relay {relay}")
                channel = client.get_transport().open_session()
                channel.exec_command(command)
                with self.lock:
                    if self.stopping:
                        process.terminate()
                    self.current["status"] = "running"
                with (directory / "client.log").open("wb") as remote_log:
                    while not channel.exit_status_ready():
                        if channel.recv_ready():
                            remote_log.write(channel.recv(65536))
                        if channel.recv_stderr_ready():
                            remote_log.write(channel.recv_stderr(65536))
                        if process.poll() is not None:
                            break
                        time.sleep(0.15)
                    deadline = time.monotonic() + 45
                    while not channel.exit_status_ready() and time.monotonic() < deadline:
                        if channel.recv_ready():
                            remote_log.write(channel.recv(65536))
                        if channel.recv_stderr_ready():
                            remote_log.write(channel.recv_stderr(65536))
                        time.sleep(0.1)
                    if not channel.exit_status_ready():
                        raise RuntimeError("EX001 Client did not confirm STOP/CLOSE")
                    while channel.recv_ready():
                        remote_log.write(channel.recv(65536))
                    while channel.recv_stderr_ready():
                        remote_log.write(channel.recv_stderr(65536))
                remote_status = channel.recv_exit_status()
                # The agent shuts several servers down after the client leaves; give it
                # room, and do not report a successful client session as a failure just
                # because local cleanup was slow.
                try:
                    agent_status = process.wait(150)
                except subprocess.TimeoutExpired:
                    with (directory / "runner.log").open("a", encoding="utf-8") as logs:
                        logs.write("\nAgent did not exit after the client stopped; terminating.\n")
                    process.terminate()
                    try:
                        agent_status = process.wait(20)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        agent_status = process.wait()
                    final_status = {"status": "completed",
                                    "note": "官方 Client 已结束；本地 Agent 清理超时被终止，"
                                            "回合数据已落盘"}
                if remote_status:
                    raise RuntimeError(f"Official EX001 Client returned {remote_status}")
                if agent_status and not self.stopping:
                    raise RuntimeError(f"Agent returned {agent_status}")
        except Exception as error:
            with (directory / "runner.log").open("a", encoding="utf-8") as logs:
                logs.write(f"\nWorkflow error: {type(error).__name__}: {error}\n")
            final_status = ({"status": "stopped"} if self.stopping else
                            {"status": "error", "error": f"{type(error).__name__}: {error}"})
        finally:
            if process is not None and process.poll() is None:
                process.terminate()
                try:
                    process.wait(10)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            if channel is not None:
                channel.close()
            if client is not None:
                client.close()
            with self.lock:
                self.process = None
                self.current.update(final_status)


class JsonGZip:
    """Compress only JSON bodies; never touch streaming or already-encoded bytes.

    Starlette's generic GZip middleware buffers every response, which stalls
    MJPEG and SSE forever.  The console only needs compression for its JSON
    endpoints, so this filter is deliberately narrow.
    """

    def __init__(self, app, minimum_size=1024):
        self.app = app
        self.minimum_size = minimum_size

    async def __call__(self, scope, receive, send):
        if scope["type"] != "http":
            return await self.app(scope, receive, send)
        headers = {key.lower(): value for key, value in scope["headers"]}
        if b"gzip" not in headers.get(b"accept-encoding", b""):
            return await self.app(scope, receive, send)

        state = {"mode": None, "start": None, "chunks": []}

        async def wrapped(message):
            if state["mode"] is None:
                if message["type"] == "http.response.start":
                    content_type = ""
                    for key, value in message["headers"]:
                        if key.lower() == b"content-type":
                            content_type = value.decode("latin-1").lower()
                    state["mode"] = ("buffer" if content_type.startswith("application/json")
                                     else "pass")
                    if state["mode"] == "buffer":
                        state["start"] = message
                        return
                else:
                    state["mode"] = "pass"
            if state["mode"] == "pass":
                await send(message)
                return
            if message["type"] == "http.response.start":
                return
            if message["type"] != "http.response.body":
                await send(message)
                return
            state["chunks"].append(message.get("body", b""))
            if message.get("more_body", False):
                return
            start = state["start"]
            body = b"".join(state["chunks"])
            out = [(key, value) for key, value in start["headers"]
                   if key.lower() not in {b"content-length", b"content-encoding"}]
            if len(body) >= self.minimum_size:
                body = gzip.compress(body, compresslevel=6)
                out.append((b"content-encoding", b"gzip"))
                out.append((b"vary", b"Accept-Encoding"))
            out.append((b"content-length", str(len(body)).encode()))
            await send({"type": "http.response.start", "status": start["status"],
                        "headers": out})
            await send({"type": "http.response.body", "body": body, "more_body": False})

        await self.app(scope, receive, wrapped)


def make_app(tasks):
    app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None)
    app.add_middleware(JsonGZip, minimum_size=1024)

    @app.get("/task")
    def task_view():
        return FileResponse(HERE / "task_console.html", headers={"Cache-Control": "no-store"})

    @app.get("/api/task")
    def task_state():
        return tasks.state()

    @app.post("/api/task")
    def start_task(task: TaskRequest):
        return tasks.start(task)

    @app.post("/api/task/stop")
    def stop_task():
        return tasks.stop()

    @app.post("/api/task/steer")
    def steer_task(message: SteerRequest):
        tasks.steer(message.instruction)
        return {"queued": True}

    @app.get("/api/task/frame/{camera}.jpg")
    def latest_frame(camera: str):
        data = tasks.live_frame(camera)
        if data is None:
            raise HTTPException(404, "还没有实机画面")
        return Response(content=data, media_type="image/jpeg",
                        headers={"Cache-Control": "no-store"})

    @app.get("/api/task/live.mjpg")
    def live_stream(camera: str = "front"):
        if camera not in CAMERAS:
            raise HTTPException(404, "未知相机")
        interval = 1 / 5

        async def frames():
            while True:
                data = tasks.live_frame(camera)
                if data is not None:
                    yield (b"--frame\r\nContent-Type: image/jpeg\r\n"
                           b"Cache-Control: no-store\r\n\r\n" + data + b"\r\n")
                await asyncio.sleep(interval)

        return StreamingResponse(frames(), media_type="multipart/x-mixed-replace; boundary=frame",
                                 headers={"Cache-Control": "no-store"})

    @app.get("/api/task/wallx")
    def wallx_calls():
        return tasks.wallx_entries()

    @app.get("/api/task/telemetry")
    def task_telemetry():
        return tasks.telemetry()

    @app.get("/api/task/telemetry/joints")
    def task_joint_samples(since: int = 0, limit: int = 4096):
        return tasks.joint_samples(since, limit)

    @app.post("/api/task/telemetry/joints/pause")
    def task_joint_pause(paused: bool = True):
        return tasks.pause_joints(paused)

    @app.get("/api/task/wallx/{index}/{camera}.jpg")
    def wallx_frame(index: str, camera: str):
        data = tasks.wallx_image(index, camera)
        return Response(content=data, media_type="image/jpeg",
                        headers={"Cache-Control": "no-store"})

    @app.get("/api/task/events")
    async def task_events(request: Request):
        async def events():
            last_key = None
            while not await request.is_disconnected():
                state = tasks.state()
                directory = tasks.root / "control" / state.get("id", "")
                turns_file = directory / "agent_turns.jsonl"
                turns, partial = [], ""
                if turns_file.exists():
                    try:
                        raw = turns_file.read_text(encoding="utf-8")
                    except OSError:
                        raw = ""
                    if raw and not raw.endswith("\n"):
                        raw, _, partial_line = raw.rpartition("\n")
                        partial = partial_line
                    for line in raw.splitlines():
                        try:
                            turns.append(json.loads(line))
                        except ValueError:
                            continue
                    turns = turns[-40:]
                text = "".join(turn.get("text") or "" for turn in turns) + partial
                key = (state, text, len(turns))
                if key != last_key:
                    last_key = key
                    yield "data: " + json.dumps(
                        dict(state, text=text, turns=turns, partial=partial),
                        ensure_ascii=False) + "\n\n"
                await asyncio.sleep(0.4)
        return StreamingResponse(events(), media_type="text/event-stream",
                                 headers={"Cache-Control": "no-store", "X-Accel-Buffering": "no"})

    app.mount("/", create_monitor_app(RunCollection(tasks.root)))
    return app


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--robot", required=True)
    parser.add_argument("--relay-base", required=True)
    parser.add_argument("--known-hosts", required=True)
    parser.add_argument("--live-url", default=None,
                        help="Optional live camera page already serving the same robot")
    parser.add_argument("--live-base", default=None,
                        help="Optional base URL of that live camera feed (for embedded streams)")
    parser.add_argument("--observe-url", default=None,
                        help="Base URL of the read-only observe service (joint/system telemetry)")
    parser.add_argument("--client-container", default=None,
                        help="EX001 client container name; discovered on the robot when omitted")
    parser.add_argument("--port", type=int, default=8777)
    args = parser.parse_args()
    if not os.environ.get("UNI_ROBOT_AGENT_SKILLS_DIR"):
        raise SystemExit("Set UNI_ROBOT_AGENT_SKILLS_DIR to the persistent official skill library")
    tasks = Tasks(args.runs, args.robot, args.relay_base, args.known_hosts,
                  args.live_url, args.client_container, args.live_base, args.observe_url)
    HttpServer(make_app(tasks), "0.0.0.0", args.port).start()


if __name__ == "__main__":
    main()
