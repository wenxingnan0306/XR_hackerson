# 量子一号 Pro 仿真 + uni-robot-agent 部署实录（Docker / Windows）

本文件记录实际跑通的步骤与验证结果，补充 `README_WINDOWS.md`。

## 0. 一句话结论

镜像 `quanta-sim:local`（约 4.7 GB）已在本机构建成功，容器内：

- 9 个脚本回合（D1/D2/D3 × Case 1-3）全部 `task_success=true`、10.0 分；
- 10 项单元测试通过（含三路相机渲染、碰撞矩阵）；
- **DeepSeek 作为真实 LLM planner 跑通**，并在原生控制台可见工具调用；
- **WALL-X VLA 作为 planner 可调用的 `vla_act` 工具跑通**（推理 ~75 ms / 32 帧）；
- 可视化：`gui.py`（8890）、URA 原生控制台（8770，已汉化 + 加粗黑体）。

## 1. 与原始文档的差异（踩坑记录）

| 问题 | 现象 | 处理 |
|---|---|---|
| Docker Hub 不可达 | `TLS handshake timeout` | Docker Desktop 设 `ProxyHttpMode=manual`，代理指向本机 127.0.0.1:7897 |
| `deb.debian.org` 502 / 370 kB/s | apt 失败 | Dockerfile `APT_MIRROR=https://mirrors.huaweicloud.com` |
| PyPI 慢 | 拉 1 GB 依赖 | `PIP_INDEX_URL=https://mirrors.ustc.edu.cn/pypi/simple`，`pypi.org` 兜底（USTC/TUNA 缺 `openai-codex-cli-bin`） |
| `bash -lc` 丢 venv | `ModuleNotFoundError` | `/etc/profile.d/quanta-sim.sh` 恢复 PATH |
| 脚本挂载到 `/workspace/` 根 | `../..` 解析成 `/` | 脚本必须放在 `02_projects/quanta_sim/` 下 |

## 2. 构建与启动

```powershell
cd quanta_sim_docker
docker build -t quanta-sim:local .

docker run -d --name quanta -e MUJOCO_GL=osmesa `
  -e QUANTA_KEYS_FILE=/workspace/keys/quanta_keys.env `
  -p 8770:8770 -p 8890:8890 -p 8891:8891 `
  -v "${PWD}\keys:/workspace/keys" `
  -v "${PWD}\runs:/workspace/.work/quanta-runs" `
  quanta-sim:local sleep infinity
```

## 3. API key

```bash
python -B 02_projects/quanta_sim/keys_ui.py --host 0.0.0.0 --port 8891   # 浏览器 http://127.0.0.1:8891
```
写入 `quanta_sim_docker\keys\quanta_keys.env`（600）。实测可用：

```
LLM_BASE_URL=https://api.deepseek.com/v1
LLM_MODEL=deepseek-flash          # 支持图像输入；deepseek-v4-pro 是纯文本，agent 用不了
VLA_ENDPOINT=wss://maas-api.x2robot.com/v1/vla/wallx
```

## 4. 三条可视化 / 两条 API

| 用途 | 命令 | 端口 |
|---|---|---|
| 控制面板（三路**实时**相机 + 按钮 + 跑脚本策略） | `python -B 02_projects/quanta_sim/gui.py --host 0.0.0.0 --port 8890` | 8890 |
| 原生控制台看脚本回合 | `python -B 02_projects/quanta_sim/ura_monitor_demo.py --task D1 --case 1 --keep-open --monitor-host 0.0.0.0 --monitor-port 8770` | 8770 |
| 原生控制台看 **LLM + VLA** | `bash 02_projects/quanta_sim/start_llm.sh D1 1 10` | 8770 |
| 单纯实时画面（三机位 + 实测帧率） | `python -B -m quanta_sim.server --task D1 --case 1 ...` 后开 `/live` | 环境服务端口 |
| 只跑 VLA 冒烟 | `bash 02_projects/quanta_sim/run_lab.sh vla --task D1 --case 1 --frames 8` | — |
| VLA 连续（RTC）模式 | `python -B 02_projects/quanta_sim/vla_tool_demo.py --continuous --chunks 2` | — |

`start_llm.sh` 会导出 `UNI_ROBOT_AGENT_API_KEY` 与 `WALLX_API_KEY`，并把原生控制台
切换到汉化副本（不修改上游 checkout）。

## 5. 实测证据

**LLM planner**（DeepSeek `deepseek-flash`，`passthrough.responses`）：

```
[llm] vla_act credential: set
[llm] console localized to Chinese -> .../console/static
[llm] planner=deepseek-flash provider=https://api.deepseek.com/v1
[llm] dashboard http://127.0.0.1:8770
```

控制台可见 `list_skills → capture_scene → read_skill → move / vla_act` 的逐次调用，
以及 `模型请求`、`环境步数`、`决策序列`、`执行重叠` 时间线。

**VLA 工具**（经真实 URA Session 调用，非旁路脚本）：

```
TOOLS [... "vla_act" ...]
VLA_ACT success= True
{"embodiment": "quanta_x1_pro/gripper-g", "action_horizon": 32, "executed_frames": 4,
 "inference_elapsed_s": 0.725, "server_timing": {"infer_ms": 75.16}, "state_version": 4}
```

planner 侧同样成功：`exec=8, horizon=32, infer_ms=75.1`。

**WALL-X 直连**：握手 `env=x2robot`、`action_horizon=32`、`row_dt_s=0.0337`、
`trained_max_inference_delay=4`、checkpoint 165000；服务端未通告 `model`/`model_version`。

## 6. 规划器的技能库与原语

- **原语**：URA `ToolModule` 组合，`quanta_bridge.py` 注册 `quanta_sim` 集成。
  `direct` profile（默认）= `list_skills / read_skill`、`capture_scene`、`move / grasp /
  release / hold`、`vla_act`、`finish`；`clean` profile = `move / hold /
  capture_scene / finish`。
- **技能库**：Markdown，路径由 `UNI_ROBOT_AGENT_SKILLS_DIR` 指定（当前
  `02_projects/quanta_sim/skills/`）。planner 通过 `list_skills` / `read_skill`
  按需读取，不是一次性塞进 prompt。
  - `skills/general/SKILL.md`：通用操作顺序。
  - `skills/quanta_sim/SKILL.md`：D1/D2/D3 任务要点，含 `vla_act` 用法。
- **VLA 接入方式**：`ura_integration/vla_tools.py` 新增 `vla_act` 工具
  （`ToolProvider` 子类）：取三路当前帧 → JPEG → `WallxClient.infer()` →
  校验 32 帧 → G/H 工装换算 → 逐个 `StepRequest` 执行前缀。

## 7. 碰撞（重要）

原始代码把机器人↔场景碰撞整体关闭，机械臂可以直接穿过桌面。现在：

| 接触对 | 状态 |
|---|---|
| 机器人 ↔ 可移动物体 | 开 |
| 机械臂远端（link3-6 + 夹爪）↔ 桌面/场景 | 开 |
| 底座/躯干/轮子 ↔ 桌面 | 关（URDF 里本来就与桌沿重叠，开了会产生永久假接触） |
| 物体 ↔ 物体 | 开（原为关） |
| 机器人自碰撞 | 默认关，`QUANTA_SELF_COLLISION=1` 可开 |

配套修正：`driver_box` 之间 2 mm 重叠 → 缩小半宽；`HOME_LIFT` 0.30 → 0.32
（消除初始夹爪压住 `pliers` 的 2.5 mm 穿透）。

`backend.finish()` 现在返回 `collisions`：各类穿透计数与最大穿透深度，
便于判断是否发生隧穿。注意机械臂是**运动学驱动**，MuJoCo 能检测但无法阻挡，
所以这是"如实报告"而不是"物理约束"。

## 8. 渲染性能与实时画面

### 8.1 为什么原生控制台看起来「不动」

URA 的 `UA · Run console` 是**记录器**：它每 0.5 s 读一次归档快照，而快照只在
工具边界产生。所以一个 25 s 的 `move` 在执行中完全没有新帧——这是设计如此，
不是渲染慢。

### 8.2 实测各段耗时

| 环节 | 耗时 | 说明 |
|---|---|---|
| 一次控制步（17 × `mj_step`） | 4.4 ms | 物理不是瓶颈 |
| 三路 800×600 采集（关阴影） | 70 ms | 14.2 Hz |
| 单路 448×336（关阴影） | ~16.5 ms | ≈60 fps |
| 阴影开启（三路 800×600） | 892 ms | 1.1 Hz |
| 只清屏不画几何 | 4.7 ms | 软件光栅化的固定底噪 |

结论：**阴影是最大的单点开销**（占 92%）；关掉后单路线性流可以到 ~60 fps，
三路并行时每个流约 17 fps（同一进程内 GL 上下文串行，16 核也用不上）。

### 8.3 为此新增的实时通道

环境服务（`quanta_sim/server.py`）新增两个只读路由：

- `GET /live`：一个简单页面，三个机位按钮 + 实测帧率。
- `GET /live.mjpg?camera=front&fps=60`：把**当前** `MjData` 连续渲染成 MJPEG。

`gui.py` 的三路 `<img>` 直接接这条流，并删掉了原来每 650 ms 重新给 `<img>`
赋 `src` 的逻辑（那等于每次重启流，反而是卡顿来源之一）。

可选环境变量：

| 变量 | 默认 | 作用 |
|---|---|---|
| `QUANTA_LIVE_WIDTH` | 448 | 实时流宽度（高度 = 0.75×），448 是 60 fps 的实测甜点 |
| `QUANTA_LIVE_QUALITY` | `smooth` | `smooth` 关掉装饰性视觉网格（仍显示物理代理），`full` 全开 |
| `QUANTA_RENDER_SHADOWS` | `0` | 1 = 采集时开阴影（更慢但更好看） |

实测（单进程、容器内）：

```
单路 front 448 smooth     ~55-60 fps
三路并行，每路            ~17 fps
```

> 60 Hz 的硬上限在软件光栅化（OSMesa）本身：即使场景全空也要 4.7 ms/帧。
> 想要三路都到 60 fps，需要 GPU 直通（`MUJOCO_GL=egl` + 可用 GPU）或把
> 实时流放到独立进程/机器。当前 Docker Desktop 下 EGL 不可用，所以保留 OSMesa。

## 9. 控制台汉化与排版

`ura_integration/zh_console.py` + `ui_overlay/zh.js`：
- 构建期翻译 `index.html` 与 JS 里的可见字面量，运行时用 `MutationObserver`
  补上 JS 动态插入的文本（批次名、状态、计数）；
- 译文逐条对应原文，未收录的英文保持原样，不臆造；
- 引擎只改写**拷贝**到 `.work/console/static` 的资源，通过
  `QUANTA_CONSOLE_STATIC` 让子进程加载，上游 checkout 保持干净。

`ui_overlay/zh-readability.css`：加粗黑体（`Microsoft YaHei UI` / `PingFang SC` /
`Noto Sans SC`），正文 15px/1.65、`font-weight:700`，指标数字 800，
弱化文字提亮到 `#b3bdc9`，并加键盘焦点描边。

## 10. 验证命令

```bash
bash 02_projects/quanta_sim/verify_demo.sh            # 单元测试 + 9 个回合
bash 02_projects/quanta_sim/verify_demo.sh --quick    # 单元测试 + 每任务 Case 1
python -B 02_projects/quanta_sim/vla_tool_demo.py --task D1 --case 1 --frames 4
PROBE_ATTEMPTS=8 python -B 02_projects/quanta_sim/vla_probe.py   # 握手稳定性
```

## 10.1 VLA 网关的瞬时错误

实测 WALL-X 的网关偶尔对 WebSocket 升级返回 `HTTP 502`（同一 key 随后 8/8
握手成功，见 `vla_probe.py`）。因此 `vla_act` 只对**握手阶段**的瞬时错误
（502/503/504、超时、连接重置）做最多 `WALLX_ATTEMPTS`（默认 3）次重试；
凭据或协议错误不重试，推理请求本身也不重放——已下发的动作前缀不会被重复执行。

## 11. 已知边界

- 机械臂运动学驱动、吸附式抓取；D2 螺纹与 D3 袋子是代理物理，不能用于真机安全、
  增益整定或接触力验证。
- WALL-X 的合成图像不在训练分布内，接口通 ≠ 任务会做。
- D1 Case 3 需搬 16 件物体，CPU 渲染下需数分钟。

## 12. 按官方文档修正的 WALL-X 约定

依据 `x2robot.com/docs/quantax1pro/v1/model-development/wallx-api/` 四页文档
（API 接口使用说明、Client&WebSocket 通信协议、Client 端启动推理配置参数、
在 Client 启动推理），本轮修正了此前实现里的 4 处错误：

| 项目 | 之前（错） | 现在（依据文档） |
|---|---|---|
| API 动作点 | G 夹爪 TCP，按 217 mm 工装换算 | **裸法兰**；只做法兰↔仿真 TCP site 的 80.074 mm 偏移 |
| 夹爪量程 | 一律除以 1.526 | 按本体：G `0..1.526`，H `0..4.6`；仿真归一化 0..1 两边换算 |
| 请求字段 | 未控制 body 动作 | 默认 `return_body={car_pose:false, head_pose:false, lift:false}`（文档建议只动双臂） |
| chunk 衔接 | 每次新建连接、单块 | 支持 RTC：`use_rtc` + `inference_delay∈{1..4}` + `prev_action_chunk`（保留第 0 行，接上未执行行） |

同时确认并落实的其他约定：

- `normalization=provided` 时不发 `dof_mask`/`normalizer`/`robot_id`/`norm_key`；
- 三路相机 `front`/`left_wrist`/`right_wrist` 都必须传，同一次 JPEG；
- `rotation_rpy=[roll,pitch,yaw]`，`R = Rz(yaw)·Ry(pitch)·Rx(roll)`；
  坐标系「前/左/上」，与本仿真的世界系同向，**不需要额外轴变换**；
- 画面左侧是机器人的**右臂**；
- `action_horizon=32`、`row_dt_s=0.0337`；连上后第一帧是握手，要先读掉；
- 首次推理有 CUDA 图预热，读超时要留到数十秒；
- 夹爪单位是 rad（G `0..1.526`，H `0..4.6`，都是 `0=闭`）；
- `use_agent=true` 可切到带 agent 的模式（默认是裸 VLA）；
- 文档列出 5 种错误码：`unknown_embodiment`（大写 `gripper-G` 也会失败）、
  `missing_field`、`image_decode_failed`、`mixed_schema`、
  `normalization_conflict`；以及 `rtc_delay_exceeds_training`。
  `wallx.py` 的 `WallxError.hint` 会把这些映射成可操作的提示。

契约测试：`python -B -m unittest test_wallx_contract -v`（10 项，全部通过）。

### 12.1 本机实测

- **修正的直接证据**：模型预测的第一帧与该时刻实际位姿，修正前偏差 100 mm 以上，
  修正后约 25 mm（剩下的是模型自身的动作预测，不是坐标错误）。
- **连续模式**：`chunks=2`、`executed_frames=16`，
  服务端回 `rtc: {enabled: true, effective_delay: 4, trained_max_delay: 4}`。
- **planner 调用**：控制台里 `vla_act` 一次成功执行 12 帧（`chunks=1`）。
- 服务端 metadata 仍未通告 `model` / `model_version`（文档示例里断言
  `metadata["model"] == "wall-x"`）；已按「不假设存在」处理，只在输出里标
  `<not advertised>`，不伪造。

### 12.2 文档未覆盖、仍属本机观察的部分

- `cb_history` / `control_context` / `follow_gripper_zero` 这些是**真机 client**
  （x2robot_client）侧的参数，不是 WebSocket 报文字段；本仿真直连 API，
  因此不发送它们。文档也明确 `control_context` 用 `client_override` 传，
  默认 `null`。
- `interpolate_multiplier`（sync 7 / RTC 8）、`control_dt=0.005` 属于 client 的
  插值节奏；本仿真按 `row_dt_s=0.0337` 每行一次 `step_pose`，与模型步长一致。
- 文档建议 `camera_resize_width=448`；本机的实时流默认宽度也正是 448（见第 16 节）。

## 13. G 夹爪策略 + H 夹爪仿真（当前的组合）

比赛口径：`quanta_x1_pro/gripper-g`。本仓库 URDF：H 平移夹爪。

- **能对齐的**：臂的位姿。API 要裸法兰位姿，坐标系同向，偏移固定 80.074 mm。
- **不能对齐的**：夹爪机构（旋转 G vs 平移 H）、开合行程、指面几何。
  抓取仍是吸附式代理，不能据此判断真实抓取成功率。
- **显式声明**：`QUANTA_SIM_GRIPPER=h`（默认）声明仿真硬件；`vla_act` 输出里的
  `gripper_mapping.simulator_urdf_matches_policy=false` 与 `warning` 把差异写清楚。
  `WALLX_EMBODIMENT` 决定**策略**本体，两者独立配置。

## 14. 接入实机时的改动点

`vla_act` 执行动作走 URA 环境协议（`episode.env.step(StepRequest(...))`），
所以接实机不改 VLA 工具，只换环境一端：

1. 写一个 URA integration，把 `step_pose` / `capture` / `read_state` 映射到官方
   SDK（机械臂控制 + 三路相机），注册名例如 `quanta_real`；
2. 该集成的 `read_state` 必须返回**裸法兰**位姿（不是 TCP site），或在此处做
   同样的偏移换算，保证与 `wallx.py` 的约定一致；
3. 夹爪上报必须是所选本体的 API 量程（G→`0..1.526`，H→`0..4.6`）；
4. 用 `--integration quanta_real` 启动，其余（`vla_act`、技能库、监控台）不变。

实机联调不要依赖本仿真的吸附式抓取和运动学臂做安全判断。
