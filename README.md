# Quanta X1 Pro 仿真 Docker 包

这个目录可以直接拷到另一台电脑构建。包含：

- `02_projects/quanta_sim/`：仿真、D1/D2/D3 场景、Blender 资产、URA 集成、Web GUI、WALL-X 冒烟、结果；
- `01_sources/repos/Open-RUA__uni-robot-agent/`：URA 源码（固定版本，未改上游）；
- `01_sources/repos/X-Square-Robot__sdk_robot/urdf/quanta_x1/`：官方 URDF 与网格；
- `requirements.txt`：当前 Python 依赖锁定；
- `Dockerfile` / `docker-compose.yml` / `build.sh`。

**不包含**：任何 API key、`.work`、94 MB 的 G 夹爪 USD、其他研究仓库。G USD 需要时可从
`01_sources/assets/quanta_x1/quanta_x1.usd` 的原始 URL 重新下载。

## 构建

```bash
cd quanta_sim_docker
./build.sh
# 或 docker compose build
```

> 当前开发机的 Docker 客户端在，但 `admin0-2` 没有 `/var/run/docker.sock` 权限，
> 所以这里只生成了可构建的文件，未在本机实际 build。换到有 Docker 权限的机器执行即可。

## 输入 API key

```bash
docker compose run --service-ports --rm quanta bash
```

容器内：

```bash
cd /workspace
python -B 02_projects/quanta_sim/keys_ui.py --host 0.0.0.0 --port 8891
```

宿主机打开 `http://127.0.0.1:8891`，填：

- **LLM API key / base URL / model**：uni-robot-agent planner；
- **WALL-X VLA API key / endpoint**：`wallx_smoke.py` 的动作块接口。

保存位置是 `/workspace/keys/quanta_keys.env`（compose 挂载 `./keys`），权限 600。
也可以不用网页：

```bash
python -B 02_projects/quanta_sim/set_keys.py
```

`set_keys.py --show` 只看掩码，`--clear` 删除。

## 跑仿真

### 1. 只看脚本策略 + URA 原生 monitor

```bash
# 终端 1
python -B 02_projects/quanta_sim/ura_monitor_demo.py \
  --task D1 --case 1 --keep-open --monitor-port 8770

# 宿主机浏览器
http://127.0.0.1:8770
```

### 2. LLM（URA 原生 `run --monitor`）

先起环境服务：

```bash
PYTHONPATH=/workspace/02_projects/quanta_sim \
  python -B -m quanta_sim.server \
  --task D1 --case 1 --run-id d1 \
  --output-dir /workspace/.work/quanta-runs/env --port 18820
```

另开一个终端，用 `run_lab.sh`（自动 source keys）：

```bash
bash 02_projects/quanta_sim/run_lab.sh llm \
  --env-url http://127.0.0.1:18820 \
  --agent codex --model "${LLM_MODEL:-deepseek-v4.1-flash}" \
  --provider-url "${LLM_BASE_URL:-https://api.ikuncode.ai/v1}" \
  --provider-profile passthrough.responses \
  --reasoning-effort low --max-turns 10 --tool-return-mode immediate \
  --no-sam3 --task D1 --monitor --monitor-host 0.0.0.0 --monitor-port 8770 \
  --output-dir /workspace/.work/quanta-runs/llm
```

`run_lab.sh` 会从 `quanta_keys.env` 导出 `UNI_ROBOT_AGENT_API_KEY` 和
`UNI_ROBOT_AGENT_SKILLS_DIR`。打开 `http://127.0.0.1:8770` 看 LLM 的
reasoning、tool batch、三路相机和分数。

### 3. WALL-X VLA 冒烟

```bash
bash 02_projects/quanta_sim/run_lab.sh vla \
  --task D1 --case 1 --frames 8
```

它用 `WALLX_API_KEY` 请求 32 帧，把 G 夹爪 TCP 换算成 H 夹爪 TCP 后执行前 8 帧。

### 4. 回放

```bash
.work/quanta-sim-env/bin/uni-robot-agent monitor \
  --run-dir /workspace/.work/quanta-runs/<session_dir> \
  --host 0.0.0.0 --port 8770
```

## 端口

| 端口 | 用途 |
|---|---|
| 8890 | `gui.py` 控制面板（可选） |
| 8891 | `keys_ui.py` key 输入 |
| 8770 | URA 原生 monitor / replay |

## 注意

- 机械臂是运动学驱动、吸附式抓取、自碰撞关闭；视觉网格不参与碰撞。不要用于真机安全或控制器验证。
- WALL-X 合成图像不在训练分布，接口跑通不等于任务成功。
- `MUJOCO_GL=egl` 用于无显示环境；如果 EGL 不可用，改成 `MUJOCO_GL=osmesa`（需要 `libosmesa6`）。
- 不把 `keys/` 目录提交到 git。


## Windows 10/11（Docker Desktop）

`build.sh` 是 bash 脚本，**不能直接在 CMD/PowerShell 里运行**；可以用下面任一种：

### 方式 A：PowerShell（推荐）

1. 安装 Docker Desktop，切换到 **Linux containers**（WSL2 backend），不要用 Windows containers。
2. 把 `quanta_sim_docker` 目录放到 WSL 文件系统里（例如 `\\wsl$\Ubuntu\home\you\quanta_sim_docker`），比放在 `C:\` 下快很多。
3. 在 PowerShell 中：

```powershell
cd \\wsl$\Ubuntu\home\you\quanta_sim_docker
.\build.ps1
.\run.ps1
```

如果 PowerShell 阻止脚本：

```powershell
powershell -ExecutionPolicy Bypass -File .\build.ps1
```

或者直接双击/运行 `build.bat`、`run.bat`。

### 方式 B：Git Bash / WSL

```bash
./build.sh
docker compose -f docker-compose.yml -f docker-compose.windows.yml run --service-ports --rm quanta bash
```

### Windows 容器内

```bash
python -B 02_projects/quanta_sim/keys_ui.py --host 0.0.0.0 --port 8891
python -B 02_projects/quanta_sim/ura_monitor_demo.py --task D1 --case 1   --keep-open --monitor-host 0.0.0.0 --monitor-port 8770
```

宿主机打开 `http://127.0.0.1:8891` / `http://127.0.0.1:8770`。

`docker-compose.windows.yml` 做了两件事：容器用 root 运行，避免 Windows bind mount
的写权限问题；把 `MUJOCO_GL` 设为 `osmesa`，因为 Docker Desktop 的 GPU/EGL
直通不保证可用。若有可用的 GPU/EGL，可以删掉这个 override 或改回 `egl`。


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
