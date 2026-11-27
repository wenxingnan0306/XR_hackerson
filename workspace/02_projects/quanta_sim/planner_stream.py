"""Forward Responses requests, keep the planner visual, and surface public text live.

The planner proxy sits between the Codex agent and DeepSeek.  Every planning
request is accompanied by the newest EX001 observation (state plus three camera
views), so the planner never has to spend a turn fetching what the harness
already knows.  Requests from earlier turns are trimmed of this proxy's own
observation attachments; exactly one fresh observation stays in context while
the agent's own tool results remain untouched.
"""
from __future__ import annotations

import base64
import json
import time
from pathlib import Path

import httpx
from fastapi import FastAPI, Request
from fastapi.responses import JSONResponse, StreamingResponse

from official_state import measured_state

CAMERAS = ("front", "left_wrist", "right_wrist")
OBSERVATION_MARKER = "EX001 observation v"
MAX_COLLECTED_BYTES = 8 * 1024 * 1024


def json_default(value):
    return value.tolist()


def image_url(data):
    if isinstance(data, str):
        return data if data.startswith("data:") else "data:image/jpeg;base64," + data
    return "data:image/jpeg;base64," + base64.b64encode(data).decode("ascii")


def observation_input(observation, version):
    measured = json.dumps(measured_state(observation), ensure_ascii=False, default=json_default)
    items = [{"type": "input_text",
              "text": f"{OBSERVATION_MARKER}{version}. Measured state: {measured}"}]
    for camera in CAMERAS:
        image = observation["images"].get(camera)
        if image is not None:
            items.extend([{"type": "input_text", "text": camera},
                          {"type": "input_image", "image_url": image_url(image)}])
    return items


def strip_image_inputs(value):
    if isinstance(value, list):
        return [strip_image_inputs(item) for item in value
                if not isinstance(item, dict) or item.get("type") not in {"input_image", "image"}]
    if isinstance(value, dict):
        return {key: strip_image_inputs(item) for key, item in value.items()
                if not (isinstance(item, str) and item.startswith("data:image/"))}
    return value


def _content_parts(item):
    if not isinstance(item, dict):
        return ()
    content = item.get("content")
    return content if isinstance(content, list) else ()


def _is_previous_observation(item):
    return any(isinstance(part, dict) and isinstance(part.get("text"), str)
               and part["text"].startswith(OBSERVATION_MARKER)
               for part in _content_parts(item))


def rebuild_history(history, appended):
    """Keep prior turns but drop observation attachments this proxy added before."""
    kept = [item for item in normalize_history(history) if not _is_previous_observation(item)]
    if appended:
        kept.append({"role": "user", "content": appended})
    return kept


def normalize_history(history):
    if isinstance(history, str):
        return [{"role": "user", "content": history}] if history else []
    return list(history or [])


def pending_operator(path: Path, delivered: int):
    """Return complete operator lines not yet shown to the planner."""
    if not path.exists():
        return [], delivered
    lines = path.read_text(encoding="utf-8").splitlines()
    pending, index = [], delivered
    while index < len(lines):
        try:
            pending.append(str(json.loads(lines[index])))
        except ValueError:
            break
        index += 1
    return pending, index


def public_text(payload):
    """Extract assistant text from a non-streaming Responses payload."""
    if not isinstance(payload, dict):
        return ""
    if isinstance(payload.get("output_text"), str):
        return payload["output_text"]
    chunks = []
    for item in payload.get("output") or ():
        if not isinstance(item, dict) or item.get("type") != "message":
            continue
        for part in item.get("content") or ():
            if isinstance(part, dict) and part.get("type") in {"output_text", "text"}:
                text = part.get("text")
                if isinstance(text, str):
                    chunks.append(text)
    return "".join(chunks)


def _log_text(path: Path, text: str) -> None:
    if text:
        with path.open("a", encoding="utf-8") as log:
            log.write(json.dumps({"text": text}, ensure_ascii=False) + "\n")


def _log_event(path: Path, record: dict) -> None:
    with path.open("a", encoding="utf-8") as log:
        log.write(json.dumps(record, ensure_ascii=False, default=str) + "\n")


def has_tool_call(payload):
    if not isinstance(payload, dict):
        return False
    for item in payload.get("output") or ():
        if isinstance(item, dict) and item.get("type") in {"function_call", "custom_tool_call"}:
            return True
    return False


TEXT_ONLY_NUDGE = ("You replied without calling a tool. This episode only advances through "
                   "tool calls; call finish now with an honest status, or take the next "
                   "robot action.")


def make_planner_app(control, *, key: str, directory: Path, mode: str, vision: bool,
                     upstream: str = "https://api.deepseek.com/v1/responses"):
    app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None)
    directory.mkdir(parents=True, exist_ok=True)
    text_log = directory / "agent_live.jsonl"
    current_log = directory / "agent_current.jsonl"
    operator_log = directory / "operator.jsonl"
    delivered_log = directory / "agent_turns.jsonl"
    delivered = {"operator": 0, "observation": None, "text_only": False, "turn": 0}

    @app.post("/v1/responses")
    async def responses(request: Request):
        payload = await request.json()
        if not vision:
            payload = strip_image_inputs(payload)
        observation_items, new_instructions = [], []
        version = None
        if vision:
            observation, version, _ = control.latest()
            if observation is not None:
                observation_items = observation_input(observation, version)
        next_index = delivered["operator"]
        if mode == "test":
            new_instructions, next_index = pending_operator(operator_log, delivered["operator"])
        history = normalize_history(payload.get("input"))
        changed = False
        already_attached = any(_is_previous_observation(item) for item in history)
        if observation_items and (version != delivered["observation"] or not already_attached):
            history = rebuild_history(history, observation_items)
            changed = True
        if new_instructions:
            history.append({"role": "user", "content": [
                {"type": "input_text", "text": "Operator instruction: " + instruction}
                for instruction in new_instructions]})
            changed = True
        if delivered["text_only"]:
            history.append({"role": "user", "content": [
                {"type": "input_text", "text": TEXT_ONLY_NUDGE}]})
            changed = True
        if changed:
            payload["input"] = history

        client = httpx.AsyncClient(timeout=50, follow_redirects=False)
        try:
            response = await client.send(client.build_request("POST", upstream,
                headers={"Authorization": "Bearer " + key}, json=payload), stream=True)
        except httpx.RequestError:
            await client.aclose()
            return JSONResponse({"error": {"message": "DeepSeek connection failed"}}, 502)
        if 200 <= response.status_code < 300:
            delivered["operator"] = next_index
            if version is not None and observation_items:
                delivered["observation"] = version

        async def stream():
            buffer = b""
            collected = bytearray()
            logged = False
            tool_called = False
            text_parts = []
            call_names = []
            call_arguments = {}
            try:
                current_log.write_text("", encoding="utf-8")
            except OSError:
                pass

            def note(text, legacy=False):
                nonlocal logged
                if text:
                    logged = True
                    text_parts.append(text)
                    if legacy:
                        _log_text(text_log, text)
                    try:
                        with current_log.open("a", encoding="utf-8") as log:
                            log.write(json.dumps({"text": text}, ensure_ascii=False) + "\n")
                    except OSError:
                        pass

            try:
                async for chunk in response.aiter_bytes():
                    yield chunk
                    if len(collected) < MAX_COLLECTED_BYTES:
                        collected.extend(chunk[:MAX_COLLECTED_BYTES - len(collected)])
                    buffer += chunk
                    records = buffer.split(b"\n")
                    buffer = records.pop()
                    for line in records:
                        line = line.strip()
                        if not line.startswith(b"data:"):
                            continue
                        try:
                            event = json.loads(line[len(b"data:"):].strip())
                        except ValueError:
                            continue
                        if event.get("type") == "response.output_text.delta":
                            delta = event.get("delta")
                            if isinstance(delta, str) and delta:
                                _log_text(text_log, delta)
                                note(delta)
                        elif event.get("type") in {"response.output_item.added",
                                                   "response.output_item.done"}:
                            item = event.get("item")
                            if isinstance(item, dict) and item.get("type") in {
                                    "function_call", "custom_tool_call"}:
                                tool_called = True
                                name = item.get("name")
                                if name:
                                    call_names.append(name)
                                if item.get("call_id"):
                                    call_arguments[str(item["call_id"])] = item.get("arguments")
                        elif event.get("type") == "response.completed":
                            completed = event.get("response")
                            tool_called = tool_called or has_tool_call(completed)
                            for item in (completed or {}).get("output") or ():
                                if isinstance(item, dict) and item.get("type") in {
                                        "function_call", "custom_tool_call"}:
                                    name = item.get("name")
                                    if name and name not in call_names:
                                        call_names.append(name)
                            if not logged:
                                text = public_text(completed)
                                if text:
                                    note(text, legacy=not text_parts)
                if not logged and collected:
                    try:
                        parsed = json.loads(bytes(collected))
                    except ValueError:
                        parsed = None
                    tool_called = tool_called or has_tool_call(parsed)
                    text = public_text(parsed)
                    if text:
                        note(text, legacy=not text_parts)
                delivered["text_only"] = not tool_called
                with delivered_log.open("a", encoding="utf-8") as log:
                    delivered["turn"] += 1
                    log.write(json.dumps({
                        "turn": delivered["turn"], "time": time.time(),
                        "observation": version, "text": "".join(text_parts),
                        "calls": call_names, "tool_called": tool_called,
                        "operator": new_instructions,
                        "model": payload.get("model"),
                        "effort": (payload.get("reasoning") or {}).get("effort"),
                        "status": response.status_code,
                    }, ensure_ascii=False, default=str) + "\n")
            finally:
                await response.aclose()
                await client.aclose()

        return StreamingResponse(stream(), status_code=response.status_code,
            media_type=response.headers.get("content-type", "application/json"),
            headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"})

    return app
