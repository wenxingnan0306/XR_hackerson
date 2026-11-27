"""Serve the URA run console in Chinese, without patching upstream.

Every entry below is a literal string that the console itself renders; the
translation keeps the original meaning and wording density.  Nothing is added,
explained or embellished.  Unknown English text is left untouched.

Assets are copied to a scratch directory, localized there, and the upstream
server module is repointed at the copy, so the pinned checkout stays clean.
"""
from __future__ import annotations

import re
from pathlib import Path

PHRASES = {
    # chrome
    "UA · Run console": "UA · 运行控制台",
    "LOCAL · READ ONLY": "本地 · 只读",
    "Live connection": "实时连接",
    "Connecting": "连接中",
    "Connected": "已连接",
    "Disconnected": "已断开",
    # collection
    "RUN COLLECTION": "运行集合",
    "Your experiments, at a glance.": "一眼看完你的实验。",
    "Recorded results from the directories you selected.": "所选目录中已记录的结果。",
    "Filter tasks, models or directories…": "筛选任务、模型或目录…",
    "Filter runs": "筛选运行",
    "All states": "全部状态",
    "All batches": "全部批次",
    "Success": "成功",
    "Failed / error": "失败 / 错误",
    "Running": "运行中",
    "Waiting for run": "等待运行",
    "SINGLE RUN": "单次运行",
    "LIVE VIEW": "实时视图",
    "Opening run records…": "正在打开运行记录…",
    # metrics
    "Elapsed": "已用时",
    "Environment steps": "环境步数",
    "Steps remaining": "剩余步数",
    "Environment step budget used": "环境步数预算使用量",
    "Environment budget, not completion": "环境预算，不是完成度",
    "Budget unavailable": "预算不可用",
    "Task outcome": "任务结果",
    "Pending": "待定",
    "Score not provided": "未提供分数",
    "Model requests": "模型请求",
    "Recorded gateway requests": "已记录的网关请求",
    "No time budget reported": "未报告时间预算",
    # panels
    "Observation": "观测",
    "Batch console": "批次控制台",
    "Decision sequence": "决策序列",
    "Execution overlap": "执行重叠",
    "Agent messages & run details": "Agent 消息与运行详情",
    "Model request": "模型请求",
    "Execution": "执行",
    "Queue": "队列",
    "Queued": "排队中",
    "No active work reported": "未报告进行中的工作",
    "Environment not recorded": "未记录环境",
    "Environment failed": "环境失败",
    "Deployment failed": "部署失败",
    "Directory view": "目录视图",
    # viewer
    "Waiting for an observation": "等待观测",
    "Published camera frames appear here.": "已发布的相机帧会显示在这里。",
    "No frames recorded": "无记录帧",
    "Skip still intervals": "跳过静止区间",
    "Play timeline": "播放时间线",
    "Play recorded timeline": "播放已记录的时间线",
    "Pause playback": "暂停回放",
    "Enlarge observation": "放大观测",
    "Linked tool output": "关联的工具输出",
    "published observation": "已发布观测",
    "No earlier observation": "没有更早的观测",
    "Waiting for the first recorded frame": "等待第一帧记录",
    "This camera has not recorded a frame at the selected time.": "该相机在所选时间没有记录帧。",
    "Image unavailable · last loaded view retained": "图像不可用 · 保留上次加载的画面",
    # console states
    "Follow latest": "跟随最新",
    "FOLLOWING LATEST": "跟随最新",
    "PLAYING": "播放中",
    "PAUSED": "已暂停",
    "COMPLETED": "已完成",
    "SUBMITTED": "已提交",
    "DISPATCHING": "下发中",
    "Completed": "已完成",
    "Failed": "失败",
    "Finished · ungraded": "已结束 · 未评分",
    "No robot controls · original run artifacts remain authoritative":
        "无机器人控制 · 以原始运行产物为准",
    "Tool acknowledgement and execution completion are separate states.":
        "工具已确认与执行完成是两个独立状态。",
    "Acknowledged = SDK returned; completed = tool execution finished.":
        "已确认 = SDK 已返回；已完成 = 工具执行结束。",
    "Read-only · original run artifacts remain authoritative": "只读 · 以原始运行产物为准",
    "Request duration includes transport, provider wait and retries. Overlapping lanes share wall time.":
        "请求时长包含传输、服务商等待与重试。重叠泳道共享墙钟时间。",
    # vocabulary that appears inside composite strings
    "skills": "技能",
    "episode": "回合",
}

PATTERNS = [
    (re.compile(r"^Batch (\d+)$", re.IGNORECASE), r"批次 \1"),
    (re.compile(r"^(\d+) frames?$", re.IGNORECASE), r"\1 帧"),
    (re.compile(r"^of ([\d,]+) budget$", re.IGNORECASE), r"/ \1 预算"),
    (re.compile(r"^(\d+) of ([\d,]+) budget$", re.IGNORECASE), r"\1 / \2 预算"),
    (re.compile(r"^(\d+) in flight$", re.IGNORECASE), r"\1 个进行中"),
    (re.compile(r"^(\d+) requests? in flight$", re.IGNORECASE), r"\1 个请求进行中"),
    (re.compile(r"^(\d+) batches? · latest$", re.IGNORECASE), r"共 \1 个批次 · 最新"),
    (re.compile(r"^(\d+) tasks?$", re.IGNORECASE), r"\1 个任务"),
    (re.compile(r"^(\d+) runs?$", re.IGNORECASE), r"\1 次运行"),
    (re.compile(r"^(.+?) · (\d+) frames?$", re.IGNORECASE), r"\1 · \2 帧"),
]


def translate(text: str):
    """Return the Chinese rendering, or None when the string is not known."""
    stripped = text.replace("\u00a0", " ").strip()
    if not stripped:
        return None
    if stripped in PHRASES:
        return text.replace(stripped, PHRASES[stripped])
    for pattern, replacement in PATTERNS:
        if pattern.match(stripped):
            return pattern.sub(replacement, stripped)
    return None


_ATTR = re.compile(r'\b(placeholder|title|aria-label|alt)="([^"]+)"')


def translate_html(source: str) -> str:
    source = source.replace('<html lang="en">', '<html lang="zh-CN">')

    def attribute(match):
        value = translate(match.group(2))
        if value is None:
            return match.group(0)
        return '{}="{}"'.format(match.group(1), value)

    source = _ATTR.sub(attribute, source)

    def text_node(match):
        before, body, after = match.group(1), match.group(2), match.group(3)
        value = translate(body)
        if value is None:
            return match.group(0)
        return "{}{}{}".format(before, value, after)

    return re.sub(r"(>)([^<>{}]{2,120})(<)", text_node, source)


_JS_STRING = re.compile(r"'([^'\n]{3,120})'|\"([^\"\n]{3,120})\"|`([^`]{3,120})`")


def translate_script(source: str) -> str:
    def literal(match):
        body = match.group(1) or match.group(2) or match.group(3)
        value = translate(body)
        if value is None:
            return match.group(0)
        quote = match.group(0)[0]
        escaped = value.replace("\\", "\\\\").replace(quote, "\\" + quote)
        return "{}{}{}".format(quote, escaped, quote)

    return _JS_STRING.sub(literal, source)


def localize_static(static_dir: Path) -> None:
    """Rewrite the given static files in place (idempotent)."""
    for path in sorted(static_dir.glob("*.html")):
        source = path.read_text(encoding="utf-8")
        localized = translate_html(source)
        if localized != source:
            path.write_text(localized, encoding="utf-8")
    for path in sorted(static_dir.glob("*.js")):
        if path.name == "zh.js":
            continue
        source = path.read_text(encoding="utf-8")
        localized = translate_script(source)
        if localized != source:
            path.write_text(localized, encoding="utf-8")


def apply_overlay(static_dir: Path, overlay: Path) -> None:
    """Install the runtime text observer and load it from index.html (idempotent)."""
    if not overlay.is_file():
        return
    (static_dir / overlay.name).write_text(
        overlay.read_text(encoding="utf-8"), encoding="utf-8")
    index = static_dir / "index.html"
    html = index.read_text(encoding="utf-8")
    tag = 'src="/static/{}"'.format(overlay.name)
    if tag not in html:
        html = html.replace("</body>", '    <script {}></script>\n  </body>'.format(tag))
        index.write_text(html, encoding="utf-8")


def apply_styles(static_dir: Path, stylesheet: Path) -> None:
    """Load the readability stylesheet after the upstream one (idempotent)."""
    if not stylesheet.is_file():
        return
    (static_dir / stylesheet.name).write_text(
        stylesheet.read_text(encoding="utf-8"), encoding="utf-8")
    index = static_dir / "index.html"
    html = index.read_text(encoding="utf-8")
    tag = 'href="/static/{}"'.format(stylesheet.name)
    if tag not in html:
        html = html.replace("</head>", '    <link rel="stylesheet" {} />\n  </head>'.format(tag))
        index.write_text(html, encoding="utf-8")


def build_localized_copy(static_src: Path, workdir: Path, *extras: Path) -> Path:
    """Copy the console assets to ``workdir``, localize the copy, return its path.

    The editable install makes ``server.STATIC`` point into the pinned upstream
    checkout.  Rewriting files there would dirty the upstream tree, so the
    localized console is built in a scratch directory and the server module's
    ``STATIC`` constant is repointed at it instead.

    ``extras`` may contain a runtime observer (``*.js``) and a stylesheet
    (``*.css``); each is copied in and linked when it is not already present.
    """
    import shutil

    target = workdir / "static"
    target.mkdir(parents=True, exist_ok=True)
    for item in static_src.iterdir():
        if item.is_file():
            shutil.copy2(item, target / item.name)
    localize_static(target)
    for extra in extras:
        if extra.suffix == ".js":
            apply_overlay(target, extra)
        elif extra.suffix == ".css":
            apply_styles(target, extra)
    return target


def point_server_at(static_dir: Path) -> None:
    """Make the upstream monitor serve ``static_dir`` instead of the package copy."""
    import uni_robot_agent.ui.web.server as server

    server.STATIC = Path(static_dir)
