"""Small local form for entering the LLM and WALL-X VLA API keys.

Run:
  .work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/keys_ui.py --port 8891

Open http://127.0.0.1:8891, fill the fields, save.  The file is 0600 and is
never sent anywhere by this page.  In Docker use --host 0.0.0.0 and publish 8891.
"""
from __future__ import annotations

import argparse
import html
from pathlib import Path

import uvicorn
from fastapi import FastAPI, Form
from fastapi.responses import HTMLResponse

from set_keys import DEFAULT, FIELDS, mask, read_keys, write_keys

app = FastAPI(title="Quanta API key input")


def page(message: str = "") -> str:
    values = read_keys(DEFAULT)
    rows = []
    for key, label, secret, default in FIELDS:
        kind = "password" if secret else "text"
        value = "" if secret else html.escape(values.get(key, "") or default)
        placeholder = "已设置，留空保留" if secret and values.get(key) else ""
        rows.append(f'''<label>{html.escape(label)}
          <input name="{key.lower()}" type="{kind}" value="{value}" placeholder="{placeholder}"></label>''')
    status = "，".join(f"{label}={'已设置' if values.get(key) else '未设置'}"
                       for key, label, secret, _ in FIELDS if secret)
    return f"""<!doctype html><html lang="zh"><head><meta charset="utf-8">
<title>Quanta API keys</title>
<style>
:root {{ color-scheme: dark; }}
body {{ margin:0; background:#101318; color:#e8edf3; font:14px/1.5 system-ui,"Noto Sans SC",sans-serif; }}
main {{ max-width:620px; margin:40px auto; background:#181d24; border:1px solid #2b333e;
        border-radius:14px; padding:24px; }}
h1 {{ font-size:20px; margin:0 0 6px; }}
p {{ color:#8d9aa9; }}
label {{ display:block; margin:14px 0 6px; color:#c9d3df; }}
input {{ width:100%; box-sizing:border-box; padding:10px; border-radius:8px;
         border:1px solid #2b333e; background:#11161c; color:#e8edf3; font:inherit; }}
button {{ margin-top:20px; padding:10px 18px; border-radius:8px; border:1px solid #376b53;
          background:#203a30; color:#c9f5df; font:inherit; cursor:pointer; }}
.ok {{ color:#9be7c4; }} .warn {{ color:#e6b36a; }}
code {{ color:#c9f5df; }}
</style></head><body><main>
<h1>Quanta API key 输入</h1>
<p>LLM 用于 uni-robot-agent 的 planner；WALL-X VLA key 用于动作块接口。
文件写到 <code>{html.escape(str(DEFAULT))}</code>，权限 600，不进入仓库。</p>
<p>当前：{status}</p>
<p class="ok">{html.escape(message)}</p>
<form method="post" action="/save">
  {''.join(rows)}
  <button type="submit">保存到本机</button>
</form>
<p class="warn">只在本机监听；不要把此页面暴露到公网。填写后可用
<code>set_keys.py --show</code> 查看掩码状态。</p>
</main></body></html>"""


@app.get("/", response_class=HTMLResponse)
def index() -> str:
    return page()


@app.post("/save", response_class=HTMLResponse)
def save(
    llm_api_key: str = Form(""),
    llm_base_url: str = Form(""),
    llm_model: str = Form(""),
    vla_api_key: str = Form(""),
    vla_endpoint: str = Form(""),
) -> str:
    values = read_keys(DEFAULT)
    for key, value in (("LLM_API_KEY", llm_api_key), ("LLM_BASE_URL", llm_base_url),
                       ("LLM_MODEL", llm_model), ("VLA_API_KEY", vla_api_key),
                       ("VLA_ENDPOINT", vla_endpoint)):
        if value.strip():
            values[key] = value.strip()
    for key, _, _, default in FIELDS:
        if not values.get(key) and default:
            values[key] = default
    write_keys(DEFAULT, values)
    return page(f"已保存到 {DEFAULT}（权限 600）")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8891)
    args = parser.parse_args()
    print(f"Key input: http://{args.host}:{args.port}", flush=True)
    uvicorn.run(app, host=args.host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
