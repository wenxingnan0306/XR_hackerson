# 量子一号 Pro 仿真 · Windows 使用说明

本包用于在 Windows 10/11 上通过 Docker Desktop 运行量子一号 Pro 的
D1/D2/D3 仿真、URA 原生监控/回放和 LLM/VLA 接口。

## 1. 压缩包里有什么

```
quanta_sim_docker/            # Docker 构建包（主要使用这个）
  Dockerfile
  docker-compose.yml
  docker-compose.windows.yml
  build.ps1 / build.bat       # Windows 构建脚本
  run.ps1 / run.bat           # Windows 进入容器脚本
  workspace/
    02_projects/quanta_sim/   # 仿真、场景、Blender 资产、URA 集成、结果
    01_sources/repos/Open-RUA__uni-robot-agent/       # URA 源码
    01_sources/repos/X-Square-Robot__sdk_robot/urdf/quanta_x1/  # 官方 URDF/网格
    requirements.txt
project_snapshot.tar.gz       # 项目与证据快照
quanta_harness.bundle         # git 历史
opencode_session.md           # 本次会话记录（已脱敏）
SESSION_NOTES.md              # 开发摘要
MANIFEST.sha256               # 文件校验和
```

## 2. 安装 Docker Desktop

1. Windows 10/11 64 位，开启 BIOS 虚拟化。
2. 安装 Docker Desktop，选择 **WSL 2 backend**。
3. 启动 Docker Desktop，确认状态是 **Linux containers**（不是 Windows containers）。
4. PowerShell 里验证：

```powershell
docker version
docker compose version
```

两个命令都要有输出。`docker` 找不到时，先启动 Docker Desktop 并等托盘图标变绿。

## 3. 解压

右键 zip → “全部解压缩”。建议放在简单路径，例如：

```
C:\quanta_sim
```

如果熟悉 WSL，建议放到 WSL 文件系统（构建和文件读写更快），例如：

```
\\wsl$\Ubuntu\home\你的用户名\quanta_sim
```

> 路径不要包含中文、空格或特殊符号，能避免 Docker 挂载问题。

## 4. 构建镜像

PowerShell 进入 `quanta_sim_docker`：

```powershell
cd C:\quanta_sim\quanta_sim_docker
.\build.ps1
```

如果 PowerShell 提示“禁止运行脚本”：

```powershell
powershell -ExecutionPolicy Bypass -File .\build.ps1
```

也可以直接运行 `build.bat`，或者：

```powershell
docker build -t quanta-sim:local .
```

首次构建要下载 Python 镜像和依赖，约 1 GB，耐心等待。构建成功会看到
`Built quanta-sim:local`。

> 如果 Docker Desktop 是 Windows containers 模式，`FROM python:3.12-slim-bookworm`
> 会失败；切换到 Linux containers 再构建。

## 5. 进入容器

```powershell
.\run.ps1
```

或：

```powershell
build.bat
run.bat
```

`run.ps1` 实际执行：

```powershell
docker compose -f docker-compose.yml -f docker-compose.windows.yml run --service-ports --rm quanta bash
```

`docker-compose.windows.yml` 让容器以 root 运行（避免 Windows 挂载目录写权限问题），
并把 `MUJOCO_GL` 设为 `osmesa`（Docker Desktop 的 GPU/EGL 直通不保证可用）。

## 6. 输入 LLM 和 VLA 的 API key

进入容器后：

```bash
cd /workspace
python -B 02_projects/quanta_sim/keys_ui.py --host 0.0.0.0 --port 8891
```

Windows 浏览器打开：

**http://127.0.0.1:8891**

填写：

- **LLM API key / base URL / model**：uni-robot-agent 的 planner；
- **WALL-X VLA API key / endpoint**：WALL-X 动作块接口。

点“保存到本机”。文件写在容器的 `/workspace/keys/quanta_keys.env`，对应
Windows 的 `quanta_sim_docker\keys\quanta_keys.env`，权限 600。

也可以用终端输入（不会回显 key）：

```bash
python -B 02_projects/quanta_sim/set_keys.py
python -B 02_projects/quanta_sim/set_keys.py --show
```

> `keys/` 不要上传 GitHub，不要发给别人。

## 7. 跑脚本策略 + URA 原生实时/回放

容器内：

```bash
python -B 02_projects/quanta_sim/ura_monitor_demo.py \
  --task D1 --case 1 --keep-open \
  --monitor-host 0.0.0.0 --monitor-port 8770
```

Windows 浏览器打开：

**http://127.0.0.1:8770**

这是 URA 自带的 `UA · Run console`，能看到：

- 三路相机实时帧；
- 步数、分数、`task_success`；
- LLM/工具调用时间线；
- 回合结束后可拖时间线回放。

`--task` 可选 D1/D2/D3，`--case` 可选 1/2/3。

## 8. 跑 LLM 回合

需要两个终端。

终端 1（容器内，启动环境服务）：

```bash
cd /workspace
PYTHONPATH=/workspace/02_projects/quanta_sim \
  python -B -m quanta_sim.server \
  --task D1 --case 1 --run-id d1 \
  --output-dir /workspace/.work/quanta-runs/env --port 18820
```

终端 2（再进一个容器，或同一容器另开 shell）：

```bash
cd /workspace
bash 02_projects/quanta_sim/run_lab.sh llm \
  --env-url http://127.0.0.1:18820 \
  --agent codex --model "${LLM_MODEL:-deepseek-v4.1-flash}" \
  --provider-url "${LLM_BASE_URL:-https://api.ikuncode.ai/v1}" \
  --provider-profile passthrough.responses \
  --reasoning-effort low --max-turns 10 \
  --tool-return-mode immediate --no-sam3 --task D1 \
  --monitor --monitor-host 0.0.0.0 --monitor-port 8770 \
  --output-dir /workspace/.work/quanta-runs/llm
```

`run_lab.sh` 自动从 `quanta_keys.env` 导出：

- `UNI_ROBOT_AGENT_API_KEY`（LLM）
- `WALLX_API_KEY`（VLA）
- `UNI_ROBOT_AGENT_SKILLS_DIR`

打开 `http://127.0.0.1:8770` 看 LLM 的 reasoning、工具调用和相机。

## 9. WALL-X VLA 冒烟

```bash
bash 02_projects/quanta_sim/run_lab.sh vla \
  --task D1 --case 1 --frames 8
```

它会请求 32 帧，把 G 夹爪 TCP 换算成 H 夹爪 TCP 后执行前 8 帧。
合成图像不在 WALL-X 训练分布，接口跑通不等于任务会做。

## 10. 回放已跑回合

```bash
.work/quanta-sim-env/bin/uni-robot-agent monitor \
  --run-dir /workspace/.work/quanta-runs/<session_dir> \
  --host 0.0.0.0 --port 8770
```

`<session_dir>` 是上一次回合打印的目录（包含 `result.json`/`trajectory.jsonl`）。

## 11. 停止

- 容器内 `exit`；
- PowerShell 里 `docker compose down`；
- 如果还有后台容器：`docker ps` 查看，再 `docker stop <id>`。

压缩包不会自动启动任何进程。

## 12. 常见问题

| 现象 | 处理 |
|---|---|
| `docker` 不是内部或外部命令 | 启动 Docker Desktop；重开 PowerShell |
| `permission denied ... docker.sock` | Windows 上通常是没有启动 Docker Desktop；Linux 上要把用户加入 docker 组 |
| `docker compose` 不存在 | 升级 Docker Desktop 到带 Compose V2 的版本 |
| 构建时 `apt-get`/`pip` 失败 | 检查网络/代理；构建需要联网 |
| PowerShell 禁止运行 `.ps1` | `powershell -ExecutionPolicy Bypass -File .\build.ps1` |
| 构建报 Windows containers | Docker Desktop 切换到 Linux containers |
| MuJoCo 报 EGL/GL 错误 | 使用 `docker-compose.windows.yml`（已设 `MUJOCO_GL=osmesa`）；或确认 `libosmesa6` 已装 |
| 端口被占用 | 改 `--port/--monitor-port`，并同步改 compose 的 `ports` |
| 路径有中文/空格导致挂载失败 | 换到 `C:\quanta_sim` 或 WSL 路径 |
| 运行很慢 | 把目录放到 WSL 文件系统；CPU 渲染比 GPU 慢 |

## 13. 当前边界

- 机械臂是运动学驱动，抓取是吸附式，自碰撞关闭；D2 螺纹、D3 袋子是代理物理。
- 视觉网格不参与碰撞。
- URA dashboard 是只读监控/回放，没有“点按钮新建任务”或聊天框。
- 本机 Codex 配额用尽；LLM 测试使用 DeepSeek Responses 端点；换机器后在 key 页面填自己的 key。
- Docker 构建需要网络；本包不含 API key。

## 14. GitHub

仓库和 Release 地址见 `README_FIRST.md` 或 GitHub 仓库首页。Release 里包含
本 Windows 压缩包、Docker tar、项目快照和 git bundle。


## GitHub

- 仓库：https://github.com/zaebraaa/quanta-x1-sim（private）
- Release：https://github.com/zaebraaa/quanta-x1-sim/releases/tag/v0.1.0
- 另一台 Windows 电脑需要先登录 GitHub（浏览器或 `gh auth login`），再下载 Release 里的
  `quanta_sim_windows.zip`。
- 命令行下载：

```powershell
gh release download v0.1.0 -R zaebraaa/quanta-x1-sim -p quanta_sim_windows.zip
```

如果仓库需要改为公开：`gh repo edit zaebraaa/quanta-x1-sim --visibility public`。
