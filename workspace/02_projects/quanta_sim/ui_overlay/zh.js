// Runtime Chinese localization for the URA run console.
//
// The console renders labels in lowercase and uppercases them with CSS, so keys
// are lowercase and whitespace-collapsed.  Each entry mirrors one literal string
// that the console itself renders; nothing is added or explained.  Unknown text
// is left untouched.
(() => {
  const PHRASES = {
    "ua · run console": "UA · 运行控制台",
    "uni-robot-agent / observe": "uni-robot-agent / 观测",
    "uni-robot-agent / observation console": "uni-robot-agent / 观测控制台",
    "observe": "观测",
    "local · read only": "本地 · 只读",
    "live connection": "实时连接",
    "connecting": "连接中",
    "connected": "已连接",
    "disconnected": "已断开",
    "run collection": "运行集合",
    "your experiments, at a glance.": "一眼看完你的实验。",
    "recorded results from the directories you selected.": "所选目录中已记录的结果。",
    "filter tasks, models or directories…": "筛选任务、模型或目录…",
    "filter runs": "筛选运行",
    "all states": "全部状态",
    "all batches": "全部批次",
    "success": "成功",
    "failed / error": "失败 / 错误",
    "running": "运行中",
    "waiting for run": "等待运行",
    "single run": "单次运行",
    "live view": "实时视图",
    "opening run records…": "正在打开运行记录…",
    "elapsed": "已用时",
    "environment steps": "环境步数",
    "steps remaining": "剩余步数",
    "environment step budget used": "环境步数预算使用量",
    "environment budget, not completion": "环境预算，不是完成度",
    "budget unavailable": "预算不可用",
    "task outcome": "任务结果",
    "pending": "待定",
    "score not provided": "未提供分数",
    "model requests": "模型请求",
    "recorded gateway requests": "已记录的网关请求",
    "no time budget reported": "未报告时间预算",
    "observation": "观测",
    "batch console": "批次控制台",
    "decision sequence": "决策序列",
    "execution overlap": "执行重叠",
    "agent messages & run details": "Agent 消息与运行详情",
    "model request": "模型请求",
    "execution": "执行",
    "queue": "队列",
    "queued": "排队中",
    "no active work reported": "未报告进行中的工作",
    "environment not recorded": "未记录环境",
    "environment failed": "环境失败",
    "deployment failed": "部署失败",
    "directory view": "目录视图",
    "waiting for an observation": "等待观测",
    "published camera frames appear here.": "已发布的相机帧会显示在这里。",
    "no frames recorded": "无记录帧",
    "skip still intervals": "跳过静止区间",
    "play timeline": "播放时间线",
    "play recorded timeline": "播放已记录的时间线",
    "pause playback": "暂停回放",
    "enlarge observation": "放大观测",
    "linked tool output": "关联的工具输出",
    "published observation": "已发布观测",
    "no earlier observation": "没有更早的观测",
    "waiting for the first recorded frame": "等待第一帧记录",
    "this camera has not recorded a frame at the selected time.": "该相机在所选时间没有记录帧。",
    "image unavailable · last loaded view retained": "图像不可用 · 保留上次加载的画面",
    "follow latest": "跟随最新",
    "following latest": "跟随最新",
    "playing": "播放中",
    "paused": "已暂停",
    "completed": "已完成",
    "submitted": "已提交",
    "dispatching": "下发中",
    "failed": "失败",
    "finished · ungraded": "已结束 · 未评分",
    "no robot controls · original run artifacts remain authoritative":
      "无机器人控制 · 以原始运行产物为准",
    "tool acknowledgement and execution completion are separate states.":
      "工具已确认与执行完成是两个独立状态。",
    "acknowledged = sdk returned; completed = tool execution finished.":
      "已确认 = SDK 已返回；已完成 = 工具执行结束。",
    "read-only · original run artifacts remain authoritative":
      "只读 · 以原始运行产物为准",
    "skills": "技能",
    "episode": "回合",
    "no batches recorded yet": "尚未记录批次",
    "execution intervals have not been recorded.": "尚未记录执行区间。",
    "waiting for recorded agent activity.": "等待已记录的 Agent 活动。",
    "tool calls will appear here": "工具调用会显示在这里"
  };
  const PREFIXES = [
    ["request duration includes transport",
      "请求时长包含传输、服务商等待与重试。重叠泳道共享墙钟时间。"]
  ];
  const PATTERNS = [
    [/^batch (\d+)$/i, (m) => `批次 ${m[1]}`],
    [/^(\d+) frames?$/i, (m) => `${m[1]} 帧`],
    [/^of ([\d,]+) budget$/i, (m) => `/ ${m[1]} 预算`],
    [/^(\d+) of ([\d,]+) budget$/i, (m) => `${m[1]} / ${m[2]} 预算`],
    [/^(\d+) in flight$/i, (m) => `${m[1]} 个进行中`],
    [/^(\d+) requests? in flight$/i, (m) => `${m[1]} 个请求进行中`],
    [/^(\d+) batches? · latest$/i, (m) => `共 ${m[1]} 个批次 · 最新`],
    [/^(\d+) tasks?$/i, (m) => `${m[1]} 个任务`],
    [/^(\d+) runs?$/i, (m) => `${m[1]} 次运行`],
    [/^(.+?) · (\d+) frames?$/i, (m) => `${m[1]} · ${m[2]} 帧`]
  ];

  function localized(raw) {
    if (!raw) return null;
    const text = raw.replace(/\s+/g, " ").trim();
    if (!text) return null;
    // Leading glyphs such as "●" or "✓" are decoration; keep them as-is.
    const lead = text.match(/^[^\p{L}\p{N}]+/u);
    const glyph = lead ? lead[0] : "";
    const label = text.slice(glyph.length).trim();
    if (!label) return null;
    const lowered = label.toLowerCase();
    const withGlyph = (value) => (glyph ? glyph.trimEnd() + " " + value : value);
    if (Object.prototype.hasOwnProperty.call(PHRASES, lowered)) {
      return withGlyph(PHRASES[lowered]);
    }
    for (const [prefix, replacement] of PREFIXES) {
      if (lowered.startsWith(prefix)) return withGlyph(replacement);
    }
    for (const [re, build] of PATTERNS) {
      const m = label.match(re);
      if (m) return withGlyph(build(m));
    }
    return null;
  }

  function visitText(node) {
    const parent = node.parentElement;
    if (!parent) return;
    if (["SCRIPT", "STYLE", "CODE", "PRE"].includes(parent.tagName)) return;
    const value = localized(node.nodeValue);
    if (value !== null && value !== node.nodeValue) node.nodeValue = value;
  }

  function visitAttributes(el) {
    for (const attr of ["title", "placeholder", "aria-label", "alt"]) {
      const raw = el.getAttribute && el.getAttribute(attr);
      if (!raw) continue;
      const value = localized(raw);
      if (value !== null) el.setAttribute(attr, value);
    }
  }

  function visit(root) {
    if (!root) return;
    if (root.nodeType === Node.TEXT_NODE) {
      visitText(root);
      return;
    }
    if (root.nodeType !== Node.ELEMENT_NODE) return;
    visitAttributes(root);
    const walker = document.createTreeWalker(root, NodeFilter.SHOW_TEXT);
    let node = walker.nextNode();
    while (node) {
      visitText(node);
      node = walker.nextNode();
    }
    if (root.querySelectorAll) {
      root.querySelectorAll("*").forEach(visitAttributes);
    }
  }

  function start() {
    visit(document.body);
    const observer = new MutationObserver((records) => {
      for (const record of records) {
        if (record.type === "characterData") visitText(record.target);
        else record.addedNodes.forEach(visit);
      }
    });
    observer.observe(document.body, { childList: true, subtree: true, characterData: true });
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", start, { once: true });
  } else {
    start();
  }
})();
