# 实机接入手册（量子一号 Pro）

依据官方三份材料：`自变量黑客松深圳场—选手指南`、`量子一号Pro 推理录制与三路相机`、
`Wallx API + 推理教程`。本文件只写实机，仿真见 `DEPLOY_NOTES.md`。

## 实机只读接入 URA

已有 Docker 镜像时，在宿主机打开一个仅本机可访问的服务端口。

```powershell
docker compose -f docker-compose.yml -f docker-compose.windows.yml run --rm --name quanta-real-observe -p 127.0.0.1:18840:18840 quanta bash
```

首次使用时，在容器内安装 SDK 并启动只读环境。`ROBOT_HOST` 填现场机器人 IP。

```bash
bash 02_projects/quanta_sim/install_real_env.sh
ROBOT_HOST=10.230.24.18 bash 02_projects/quanta_sim/run_real.sh env --host 0.0.0.0
```

宿主机可访问 `http://127.0.0.1:18840/live` 同时查看头部和左右腕镜头。URA 环境地址为
`http://127.0.0.1:18840`，集成名为 `quanta_real`。`/info` 提供相机列表和 `read_only` 状态。
`run_real.sh probe` 也默认跳过 SDK 模式切换。只读环境中的 `vla_act` 会回显指令及 WALL-X
协议字段，`cloud_called=false`、`executed_frames=0`。

仿真 `vla_act` 通过云端 WALL-X WebSocket API 调用模型。实机 SDK 左右臂参考系分别为
`left_arm_neutral` 和 `right_arm_neutral`，官方 API 的双臂位姿以机体为参考。URA 直连 SDK
的实机 `vla_act` 需要先验证两臂到机体的变换，以及下发侧的法兰约定与 G 夹爪刻度。

---

## 0. 网络规则（本机必须遵守）

**出网只有两条路：走 `127.0.0.1:7897` 代理，或走国内镜像源。二者不能叠加。**

实测（容器内，同一 18 MB wheel）：

| 路径 | 速度 |
|---|---|
| USTC 镜像，**不走代理** | **2.21 MB/s** |
| USTC 镜像 + 7897 代理 | 0.73 MB/s |
| PyPI 官方 + 7897 | 0.16 MB/s |

即：**用镜像源时要把代理关掉**，否则慢 3 倍。因此 `install_real_env.sh`
在开头 `unset` 所有 proxy 变量并设 `NO_PROXY=*`；只有下载 GitHub 上的
`x2robot` wheel（仅 44 KB、只在 GitHub）时才挑一个可用代理。

Docker Desktop 层面的 7897 保持不动：它负责 Docker Hub 和 GitHub，pip 由脚本
自己绕开。

### 为什么实机要单独一个 venv

`x2robot` 钉死 `numpy==1.26.4`，仿真环境是 `numpy 2.5.5`（MuJoCo 3.3.2 需要）。
共用一个环境必坏，所以：

| 环境 | 用途 | numpy |
|---|---|---|
| `.work/quanta-sim-env` | MuJoCo 仿真 | 2.5.5 |
| `.work/quanta-real-env` | 实机 SDK + URA | 1.26.4 |

```bash
bash 02_projects/quanta_sim/install_real_env.sh   # 已执行，验证通过
```

---

## 1. 先明确三件影响方案的事

### 1.1 机械臂是 ArtiXon Arm-6A

官方规格（x2robot.com 产品页）：6 轴、臂展 **649 mm**（不含夹爪）、负载 3 kg、
整机重 5 kg、重复定位精度 ±1 mm。

仓库里的 `quanta_x1` URDF **不是精确的 ArtiXon Arm-6A**，实测差异：

| 项 | URDF | 官方/SDK | 备注 |
|---|---|---|---|
| 臂展到法兰 | 682.8 mm | 649 mm | +33.8 mm，部分可能是参考点差异（`arm_link1` 原点 vs j2 轴线） |
| j2 上限 | 3.665 | 3.440 | **真实差异** |
| j3 下限 | −2.792 | −3.140 | **真实差异** |
| j5 限位 | ±1.571 | ±1.400 | **真实差异** |
| j6 限位 | ±1.920 | ±1.745 | **真实差异** |

后果：

- **路径 A 不受影响** —— 官方 client 自己管限位与 FK。
- **路径 B 必须按 SDK 限位钳制关节**，不能用 URDF 的，否则可能越界。
- 绝对位置桥接只有几厘米精度，直到拿到真正的 ArtiXon CAD，或在伸直位重测。

复核命令：

```bash
python -B 02_projects/quanta_sim/check_arm_specs.py
```

### 1.2 整机 URDF 未公开，但只用双臂就不需要它

官方选手指南原文：

> **量子一号 Pro 的 URDF 目前未公开。**

这条不影响我们：比赛只用双臂，而 6 轴臂的运动学只需臂本身的连杆参数。
我们已经用量测把「SDK 臂坐标系 ↔ URDF 臂坐标系」的常数解出来了（见第 5 节），
所以**不需要整机 URDF**。

代价是：仿真里的机器人几何是近似模型，不能声称是比赛机器的几何，也不能用
仿真成功率外推实机成功率。

因此代码里 `QUANTA_SIM_GRIPPER=g` 会**拒绝启动**，而不是拿别的机器人的夹爪几何顶替。

### 1.3 G 夹爪三个量程不能互相替换

| 来源 | 数值 | 含义 |
|---|---|---|
| 选手指南 FAQ | **1.89 rad**（最大张开角度） | 现场物理夹爪 |
| Wall-X API 文档 | **1.526** | API 侧的 `gripper` 数值范围 |
| SDK `set_position`（X1） | **0 .. 4.5** | SDK 自己的刻度 |
| 官方标定 `tcp_offset` | **[0.215, 0, -0.01] m** | 法兰到夹爪点的偏移（不是量程，但常被混淆） |

结论：**不要把这三个数字互相替换。** API 的 `gripper` 用 1.526 校验；SDK 的刻度由
官方 client 自己换算；物理 1.89 只用于理解硬件行程。

> 顺带修正一个流传的数字：早期文档里的「G 夹爪 217 mm」应为 **215 mm**，
> 来源是 `/opt/xr/config/calibration/gripper_tcp.yaml`。

---

## 2. 现场环境

```bash
# 局域网（插网线），密码 123
ssh xr@<机器IP>

# 进 client 容器（注意容器名，有的机器是 desktop_client-robot_client-1）
docker exec -it ex001_client-robot_client-1 bash
```

- client 镜像要求 **v00.13.11 以上**；本套 Wall-X API 对应 **v00.13.16_bright**。
  Orin 机器不要用 v00.13.09 / v00.13.10（相机不可用）。
- 三路相机网页：`http://<机器IP>/xr/config/ex001-cam3.html`
  （上方主视角，下方左/右手腕；右侧显示推理状态、录制状态和当前指令）
- 标定文件：`/opt/xr/config/calibration`

### 1.0 板子上先跑一次只读体检

```bash
scp 02_projects/quanta_sim/board_check.sh xr@<机器IP>:~/
ssh xr@<机器IP> 'bash ~/board_check.sh'
```

它会报告 client 容器与镜像版本、标定目录、三路相机页地址、官方 API 是否可达，
并**打印一条把 key 填好的完整推理命令**。不改动任何东西。

### 1.1 上场前的姿态设置（官方建议值）

腰部升到 **0.44 m**，头部 **pitch 0.24**：

```bash
source /opt/xr/bot/setup.bash

# 腰部
ros2 control switch_controllers \
  --deactivate lift_relative_movej_controller lift_joint_trajectory_controller \
  --activate lift_absolute_movej_controller \
  --best-effort
ros2 topic pub --once /lift_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.44]}"

# 头部
ros2 service call /hal/head/pan_tilt_control \
  protocol/srv/HeadPanTiltControl \
  "{yaw_position: 0.0, yaw_velocity: 0.24, pitch_position: 0.24, pitch_velocity: 0.24}"
```

### 1.2 只动双臂（推荐）

`return_body` 把底盘、头、升降从**响应**里去掉，client 就不驱动这三部分：

```bash
--return-body '{"car_pose":false,"head_pose":false,"lift":false}'
```

---

## 2. 两种接入方式，先用 A 再上 B

### 从 Uni Robot Agent 启动完整官方 Client 会话

先启动本文开头的实机只读环境，使本机 `quanta-real-observe` 服务可取图或读取状态。
在 Windows 项目目录中给 Agent 一条任务指令。API key 从当前环境读取，也可以在启动时
盲输，随后由脚本登录机端。下面的例子会启动真实硬件执行。

```powershell
.\run_official.ps1 -GripperCycle -Instruction '保持双臂位姿，先把左右夹爪完全张开，再回到夹爪开度零位。'
```

DeepSeek 是上层规划器。`official` 工具配置保留技能库、状态观测和工具回执，并提供
`move_relative`、`grasp`、`release`、`vla_act`。直接技能和 VLA 都把动作交给同一个
官方 EX001 同步客户端。同步 Client 发送下一次观测后，桥接层才确认上一段动作完成。
正常任务可在调用视觉观测工具时把图像发给 DeepSeek。`-GripperCycle` 验收采用文本和工具
回执，由官方 WALL-X 接收实机观测。验收只校验 WALL-X 预测，实际开合由直接技能执行。
会话结束后机端监督程序调用官方脚本的 STOP / CLOSE 流程，命令省略 `--home-on-stop`。

2026-11-27 实测，DeepSeek 在同一真实回合依次调用 `vla_act`、张开、归零。WALL-X 返回
每臂 32 帧，预测下发 0 帧。两只夹爪的下发目标与实测反馈如下。

| 动作 | 下发目标 | 左反馈 | 右反馈 |
| --- | ---: | ---: | ---: |
| 张开 | 1.526 | 1.5101 | 1.5112 |
| 归零 | 0 | -0.0055 | -0.0044 |

两臂起止末端位置差分别为 1.16 mm 和 2.46 mm。完整工具回执保存在
`runs/official-ex001/quanta_real_codex_1795782115_0bfe9a02/trajectory.jsonl`。

### EX001 接入验收

以目录里的三份官方材料为准。选手指南要求用机器可达的笔记本地址。WALL-X 教程第四节
给出 EX001 的同步启动参数，第五节给出 WebSocket 中继和回包校验。录制文档指定
`v00.13.16_bright`，并说明 `--record` 和 `--home-on-stop` 的行为。

- [选手指南](docs_src/guide.txt#L11)
- [WALL-X EX001 启动参数](docs_src/wallx_api.txt#L1200) 和 [中继回包校验](docs_src/wallx_api.txt#L1446)
- [推理录制与三路相机](docs_src/inference_record.txt#L3)

队友仍在操控时，在发布了 8001 的容器内启动待机入口。它提供 `/healthz`，拒绝推理连接，
无需密钥。在机器人 Client 容器内执行 `curl http://<笔记本地址>:8001/healthz` 可核对回连。

```bash
python -B 02_projects/quanta_sim/harness_bridge.py --standby
```

本次实机验收使用 `10.230.24.18`，运行中的 `ex001_client-robot_client-1` 是
`ubuntu24.04-v00.13.16_bright`，内有 `start_ex001.sh`。机器人宿主机和 Client 容器均成功
访问 `http://10.230.24.82:8001/healthz`。地址变化时改用机器人可达的笔记本地址。

现场交接完成后，先停掉占用 8001 的待机容器，再按下节启动 `passthrough`，按教程在中继
终端读入密钥。首轮通过 `LAN_IP=<笔记本地址> INSTRUCTION='<本题指令>' bash
02_projects/quanta_sim/run_harness.sh client` 生成官方 Client 命令。`--home-on-stop`
会在结束后回零，现场先确认人员和物品位置。需要实机录制时按录制文档加 `--record`。

### 方式 A：client 直连官方 API（基线）

先证明「机器 + key + client 镜像」这条链路是通的，不掺我们的代码：

```bash
bash /opt/xr/bot/x2robot_client/share/x2robot_client/scripts/start_ex001.sh \
  --attach \
  --model-address wss://maas-api.x2robot.com/v1/vla/wallx \
  --infer-type sync \
  --instruction "把桌面的螺丝套装和双面胶放进 A 篮" \
  --embodiment quanta_x1_pro/gripper-g \
  --return-body '{"car_pose":false,"head_pose":false,"lift":false}' \
  --infer-params '{"action_horizon":32,"control_dt":0.005,"interpolate_multiplier":7,"async_params":{"algorithm":"sync","api_key":"<API_KEY>"}}' \
  --home-on-stop
```

停：同终端按一次 `Ctrl+C`（带 `--home-on-stop` 会回零）。

> 手册默认 `sync`。`async`（RTC）动作更连贯，但第一次联调先用 sync 看清行为。

### 方式 B：client 指向我们的 harness（正式方案）

官方教程第五节明确支持：client 的 `--model-address` 可以指向**我们自己的 WebSocket
服务**。连接关系变成：

```
机器人 client  <--ws-->  harness_bridge.py  <--wss-->  WALL-X API
```

这带来三件官方允许的能力：

1. 读到**真实**三路图像与双臂状态（不是仿真）；
2. 每 chunk 改写 `instruction` 为**子目标**（教程原文允许）；
3. **调整模型输出的动作**（指南 FAQ 原文允许）。

而且 client 保留全部底层控制与保护，我们不接管电机。

#### 2.1 在笔记本上启动 harness

笔记本必须能被机器人访问（局域网），并允许 8001 入站：

Docker 启动容器时需要发布中继端口。`START_HERE.md` 的 `docker run` 示例已发布
8001，默认 Compose 和 `run.ps1` 只发布仿真端口。

```bash
export QUANTA_KEYS_FILE=<你的 keys 文件>
python -B 02_projects/quanta_sim/harness_bridge.py \
  --mode passthrough --record ./runs/real --max-chunks 20
```

或使用封装脚本（自动选 venv、读 key、打印 client 命令）：

```bash
bash 02_projects/quanta_sim/run_harness.sh test      # 先用仿真自测中继（推荐）
bash 02_projects/quanta_sim/run_harness.sh start     # 启动，并打印 client 命令
bash 02_projects/quanta_sim/run_harness.sh client    # 只再打印一次 client 命令
bash 02_projects/quanta_sim/run_harness.sh replay    # 复盘已录制的会话
bash 02_projects/quanta_sim/run_harness.sh stop
```

看到 `[harness] listening on ws://0.0.0.0:8001` 即就绪。三种模式：

| 模式 | 作用 | 何时用 |
|---|---|---|
| `passthrough` | 原样转发，只记录 | **第一次联调必用**：机器人表现与直连官方 API 完全一致，才能证明中间层透明 |
| `clamp` | 转发后按工作空间/单帧跳变/夹爪范围钳制 | 调好方向、确认动作合理之后 |
| `subgoal` | 每 chunk 用 LLM 把 instruction 换成子目标 | 要做任务分解时 |

`run_harness.sh test` 用仿真当假 robot client 验证中继，实测 3 个 chunk 全部
转发成功（首帧预测与实测 32–94 mm，随指令变化；握手、图像、状态、动作都对）。

#### 2.2 让机器 client 指向它

假设笔记本 IP 是 `192.168.1.20`：

```bash
bash /opt/xr/bot/x2robot_client/share/x2robot_client/scripts/start_ex001.sh \
  --attach \
  --model-address ws://192.168.1.20:8001 \
  --infer-type sync \
  --instruction "把桌面的螺丝套装和双面胶放进 A 篮" \
  --embodiment quanta_x1_pro/gripper-g \
  --return-body '{"car_pose":false,"head_pose":false,"lift":false}' \
  --infer-params '{"action_horizon":32,"control_dt":0.005,"interpolate_multiplier":7,"async_params":{"api_schema":"public_v2","normalization":"provided","algorithm":"sync"}}' \
  --home-on-stop
```

注意：**这条命令不带 `api_key`**，key 由 harness 连接云端时使用。

harness 侧会打印 `client connected`、每 10 个 chunk 的速率；`--record` 会保存每个
chunk 的三路 JPEG 与状态到 `runs/real/obs_XXXXX/`，并写 `chunks.jsonl`。

#### 2.3 synced 验证点

`--max-chunks 20` 让第一次跑有明确上限。检查：

- `[harness] client connected; API metadata: ... horizon=32`
- 每 chunk 往返 200–800 ms（首帧含 CUDA 预热，可达数秒）
- `chunks.jsonl` 里同一 chunk 的 `state` 与图像时间接近

**这一步不需要真机也能先跑通**：容器里可以用仿真当假 client ——

```bash
bash 02_projects/quanta_sim/run_harness.sh test
```

本机实测（3 个 chunk）：握手 `horizon=32 row_dt=0.0337`；往返 508–814 ms；
首帧预测与实测位姿相差 32–94 mm（随指令不同而变化，说明输出是真实预测而不是
回显状态）。**注意**：早先同一套代码在「无动作」指令下首帧只差 2.6–4.1 mm，
所以不要用「首帧偏差小」当作坐标正确的唯一证据；判断坐标约定要用
`compare_fk.py` 对实机位姿做核对。

#### 2.4 开 clamp 之前先量一次工作空间

```bash
# 现场量出来的安全盒，单位米，base 系
cat > /tmp/ws.json <<'JSON'
{"x": [0.20, 0.75], "y": [-0.45, 0.45], "z": [0.80, 1.25]}
JSON

python -B 02_projects/quanta_sim/harness_bridge.py \
  --mode clamp --workspace-json /tmp/ws.json \
  --max-position-jump-m 0.02 --gripper-max 1.526 \
  --record ./runs/real --max-chunks 20
```

`--max-position-jump-m` 是**每帧**位移上限（帧间隔 33.7 ms）。0.02 m/帧 ≈ 0.6 m/s，
先保守。`--min-z-m` 可单独设下限防压桌。

---

## 3. 录制与复盘（官方流程）

三种录制：

1. **推理时录制**（推荐，client ≥ v00.13.16）：推理命令末尾加 `--record`，
   ```bash
   --record --bag-name "螺丝入篮"
   ```
   包在宿主机 `/home/xr/bagfiles/bags_local/`，同名 `.json` 在旁边。
   停止：同一终端按一次 `Ctrl+C`，脚本依次停推理、结束录制、封包、回零。
   注意：**机器人静止约 30 秒 recorder 会取消录制**（只打 WARN，不停推理）。
2. **两个终端手动录制**（未升级镜像的机器）：`docker exec -it ex001-recorder-1 bash`，
   `ros2 service call /bag_recorder/recorder_act ... "{act: 1, ...}"` 开始，
   `act: 3` 停止。开始/停止要同一个人操作。
3. **三路相机网页**查看已封装的包与回放。

解析包（不需要 ROS，Mac/Windows/Linux 都行）：

```bash
scp xr@<机器IP>:/home/xr/bagfiles/bags_local/<包名>.tar .
pip install mcap mcap-ros2-support zstandard imageio-ffmpeg
python parse_bag.py <包名>.tar
```

输出：`summary.txt`（时长/话题/条数）、`videos/*.mp4`（头部 `camera_head_front`、
左腕 `camera1`、右腕 `camera3`）、`csv/*.csv`（`joint_states`、`*_arm__end_pose`、
`*pose_cmd`、夹爪指令；首列 `t_s`）。

> **不要**在机器人上 `ros2 bag play`：包里含发给手臂的指令，回放会让手臂动。

录制包可用 `parse_bag.py` 的 CSV 反查两件事：`*_arm__end_pose` 的单位/参考点，
以及 `*pose_cmd` 与模型输出动作的对应关系。这比猜更可靠。

---

## 4. 现场流程（比赛当天）

1. 开机、`ssh xr@<IP>`，进 client 容器；
2. 腰部 0.44、头部 0.24（见 1.1）；
3. 笔记本启动 harness（`passthrough`，`--max-chunks` 设上限），确认可被访问；
4. client 指向 harness，输入本题指令；
5. **每题 8 分钟从机械臂开始动作计时**；掉线或官方 WALLX 超时可重测（最迟 15:00 前）；
6. 结束：client 侧 `Ctrl+C`，再停 harness；

排查：

| 现象 | 处理 |
|---|---|
| `401` | 先对照入参（`embodiment` 拼写、`normalization=provided`）；截图给工作人员并说明是否偶发 |
| 首 chunk 很慢 | 正常：首轮 CUDA 图预热，等待设到 60 s |
| 动作方向不对 | 查 base 系与 RPY 顺序（`Rz·Ry·Rx`），先用单轴平移验证 |
| 抓取总是偏高/偏低 | 原点不一致（法兰 vs TCP）；用录制包的 `*_arm__end_pose` 核对 |
| 夹爪几乎不动/夹到底 | 量程方向不一致；用全开/全闭/中间三点验证，注意 API 1.526 vs SDK 4.5 |

---

## 5. 比赛约束（来自指南）

- 每队机器与 IP 现场私发；局域网插网线，或用 tailscale 的 100.x IP。
- Agent 用的大模型自选，**只有 WALL-OSS-1.0 的 key 由组委会提供**。
- 可以用 harness 调整官方 VLA 输出动作。
- 上场后由选手自行输入每题指令并启动推理。
- B 榜正式盲测 11-29 11:00–14:00，每队一次。

## 6. 仍然未知、必须现场确认

1. **官方 X1 Pro URDF 未公开** → 仿真几何与比赛机器不完全一致，不能外推成功率。
2. `metadata` 实测未通告 `model` / `model_version`，而文档示例断言
   `model=wall-x`、`model_version=2610-dualhead-v2`；已按「不假设存在」处理。
3. G 夹爪三个量程（物理 1.89 / API 1.526 / SDK 4.5）之间的换算由 client 负责，
   我们未验证其单调性与端点，只按 API 范围做钳制。
4. `async`（RTC）模式下 client 的 `prev_action_chunk` 是否采用我们改写后的动作，
   需在 `clamp` 模式实测一次（理论上采用，因为 client 从收到的 reply 构造）。
5. **路径 B（URA 直接调 SDK）的动作执行仍待验证**。实机只读入口见本文开头。
   `set_end_pose` 的参考点、左右臂到机体的变换、夹爪刻度需要单独量测和闭环核对。

## 7. 两条路径的关系

| | 路径 A（harness 中继） | 路径 B（URA 直接调 SDK） |
|---|---|---|
| 谁执行动作 | 官方 client | 我们的 `real_backend` |
| 谁提供底层保护 | 官方 client | 需自己保证 |
| 需要 config 里的 pose 约定 | 否（client 负责） | 是（`pose_convention`） |
| 已验证 | 中继协议（仿真假 client，3 chunk） | 实机只读接入，动作执行待验证 |
| 建议 | **先用它上场** | 赛后再推进 |

路径 A 的 harness 里已经可以做 LLM 子目标分解与动作钳制，这覆盖了比赛里
「用 harness 调整 VLA 输出」的需求，同时把风险留在官方执行器上。

## 8. 核对过的实机环境

容器内已验证：

```
x2robot 1.1.2  (py3-none-any wheel, 官方 release)
numpy 1.26.4   (SDK 钉死，故与仿真分 venv)
websockets 17.4, msgpack 1.2.4
uni-robot-agent ← 01_sources/repos/Open-RUA__uni-robot-agent
quanta_real 集成可加载，profiles: clean / direct
harness_bridge / subgoal_planner / real_backend 均可导入
mujoco 不在该环境（预期：仿真留在 .work/quanta-sim-env）
```
