# 接手须知（先读这个）

这是量子一号 Pro（ArtiXon Arm-6A 双臂 + G 夹爪）的仿真 + 实机接入工作区。
目标：用 `uni-robot-agent`（URA）框架驱动官方 WALL-X VLA 模型完成任务。

---

## 1. 五分钟上手

```powershell
# 1) 装 Docker Desktop（Linux containers / WSL2），启动后确认
docker version

# 2) 构建镜像（首次约 15-25 分钟，需联网）
cd quanta_sim_docker
docker build -t quanta-sim:local .

# 3) 起常驻容器
docker run -d --name quanta -e MUJOCO_GL=osmesa `
  -e QUANTA_KEYS_FILE=/workspace/keys/quanta_keys.env `
  -p 8770:8770 -p 8890:8890 -p 8891:8891 -p 8001:8001 `
  -v "${PWD}\keys:/workspace/keys" `
  -v "${PWD}\runs:/workspace/.work/quanta-runs" `
  quanta-sim:local sleep infinity

# 4) 填 API key（浏览器 http://127.0.0.1:8891）
docker exec -it quanta bash -c "cd /workspace && python -B 02_projects/quanta_sim/keys_ui.py --host 0.0.0.0 --port 8891"

# 5) 验证仿真链路（不需要任何 key）
docker exec -it quanta bash /workspace/02_projects/quanta_sim/verify_demo.sh --quick
```

`--quick` 会跑 20+ 项单元测试加每个任务一个回合。全量是 `verify_demo.sh`（9 回合）。

---

## 2. 网络规则（**最重要，不看会浪费几小时**）

这台机器出网只有两条路，**不能叠加**：

| 场景 | 做法 |
|---|---|
| 国内镜像源（apt / pip） | **必须关掉代理**，否则慢 3 倍 |
| Docker Hub / GitHub / 外网 API | 走 `127.0.0.1:7897` 代理 |

实测数据（容器内同一 18 MB wheel）：

```
USTC 镜像，不走代理      2.21 MB/s   ← 最快
USTC 镜像 + 7897         0.73 MB/s
PyPI 官方 + 7897         0.16 MB/s
```

已经写进脚本：
- `install_real_env.sh` 开头 `unset` 所有 proxy 并设 `NO_PROXY=*`
- `run_harness.sh` 同样
- Docker Desktop 的全局代理保持 7897（负责 Docker Hub）

如果换网络，先跑 `probe_mirrors.py`（在 `docs_src/../` 里，或见 git 历史）重新测。

---

## 3. 两条路径，先走 A

```
路径 A（推荐先跑）
  机器人 client  <--ws-->  你的电脑 harness_bridge.py  <--wss-->  WALL-X API
  · 动作由官方 client 执行，底层保护不动
  · 我们只做：读真实图像 → 可选改 instruction → 可选钳制动作 → 转发

路径 B（进阶）
  你的电脑 URA  <--gRPC-->  实机 SDK
  · 我们自己 set_end_pose / set_joints
  · 需要坐标系标定（已完成，见第 5 节）
  · 未在真机上跑过完整回合
```

官方教程第五节明确支持路径 A：client 的 `--model-address` 可以指向我们自己的
WebSocket 服务。这是风险最低的接入方式。

### 路径 A 怎么跑

```bash
# 先自测中继（用仿真当假机器人，不需要真机）
docker exec -it quanta bash -c "cd /workspace && \
  QUANTA_KEYS_FILE=/workspace/keys/quanta_keys.env \
  bash 02_projects/quanta_sim/run_harness.sh test"

# 启动（会打印机器人侧要执行的完整命令）
docker exec -it quanta bash -c "cd /workspace && \
  QUANTA_KEYS_FILE=/workspace/keys/quanta_keys.env \
  LAN_IP=<你电脑的局域网IP> \
  bash 02_projects/quanta_sim/run_harness.sh start"
```

拿到打印的命令，在**机器人上**执行（进 client 容器后）。
注意命令里**没有 api_key**，key 由 harness 持有。

三种模式：

| 模式 | 作用 |
|---|---|
| `passthrough` | 原样转发 + 录制。**第一次联调必用** |
| `clamp` | 再加工作空间/单帧跳变/夹爪范围钳制 |
| `subgoal` | 每 chunk 用 LLM 把 instruction 换成子目标 |

---

## 4. API key 与两个 venv

key 文件：`quanta_sim_docker/keys/quanta_keys.env`（600，不进 git）

```
LLM_API_KEY / LLM_BASE_URL / LLM_MODEL    规划器（DeepSeek）
VLA_API_KEY / VLA_ENDPOINT                 WALL-X
```

实测可用：`LLM_BASE_URL=https://api.deepseek.com/v1`、`LLM_MODEL=deepseek-flash`
（必须支持图像输入；`deepseek-v4-pro` 是纯文本，agent 用不了）。

**必须两个 venv，不能合并**：

| 环境 | 用途 | numpy |
|---|---|---|
| `.work/quanta-sim-env` | MuJoCo 仿真 | 2.5.5 |
| `.work/quanta-real-env` | x2robot SDK + URA | 1.26.4（SDK 钉死） |

```bash
docker exec -it quanta bash /workspace/02_projects/quanta_sim/install_real_env.sh
```

---

## 5. 实机已确认的事实（都实测过，不是推断）

机器人：`10.230.24.18:50051`（SDK gRPC），`ssh xr@10.230.24.18` 密码 `123`。

| 项 | 实测结果 | 怎么得来的 |
|---|---|---|
| 型号 | `model_type = EX001` | `robot_probe.py` |
| 机械臂 | **ArtiXon Arm-6A**（官方规格：臂展 649 mm、负载 3 kg、重 5 kg） | 队内确认 + 官网核对 |
| 夹爪 | **G 型**，官方 `tcp_offset = [0.215, 0, -0.01]`，物理开度 1.89 rad | `/opt/xr/config/calibration/gripper_tcp.yaml` |
| SDK 位姿 | **裸法兰**（不含 TCP 偏移） | 两个不同姿态解出同一基座原点（spread 0.0 mm） |
| 臂基座原点 | `[-0.1185, -0.0024, -0.1185]`（URDF 系） | `arm_frame.py verify` |
| 坐标系朝向 | 轴对齐，旋转残差 0.05° | 同上 |
| 标定文件 | `/opt/xr/config/calibration/`，含相机内外参 | ssh 读取 |

### 5.1 一个必须知道的保留

仓库里这个 `quanta_x1` URDF **不是精确的 ArtiXon Arm-6A**：

| 项 | URDF | 官方/SDK |
|---|---|---|
| 臂展到法兰 | 682.8 mm | 649 mm |
| j2 上限 | 3.665 | 3.440 |
| j3 下限 | −2.792 | −3.140 |
| j5 限位 | ±1.571 | ±1.400 |
| j6 限位 | ±1.920 | ±1.745 |

后果：
- **路径 A 不受影响**（client 自己管限位和 FK）
- **路径 B 必须按 SDK 限位钳制关节**，不能用 URDF 的
- 绝对位置桥接只有几厘米精度，直到拿到真正的 ArtiXon CAD 或在伸直位重测

而且我要坦白一个方法论问题：那次「spread 0.0 mm」的验证是在**手臂折叠的近零位**做的，
末端离基座只有 11 mm，力臂极短，**对连杆长度误差不敏感**。它证明了轴向响应正确，
但不能证明连杆长度准确。要验证后者，需要把手臂伸到一个明显不同的姿态再测一次：

```bash
# 伸直位重测（会动一次手臂，约 0.35 rad，可回零）
docker exec -it quanta bash -c "cd /workspace && \
  /workspace/.work/quanta-real-env/bin/python -B \
  02_projects/quanta_sim/validate_arm_frame.py --server 10.230.24.18:50051 \
  --joint 2 --delta 0.35 --seconds 6"
```

---

## 6. G 夹爪有三个量程，别混用

| 来源 | 数值 | 含义 |
|---|---|---|
| 选手指南 | 1.89 rad | 物理最大张开角度 |
| WALL-X API | 1.526 | API 的 `gripper` 范围 |
| SDK `set_position` | 0..4.5 | SDK 自己的刻度 |

换算只由官方 client 负责。我们只在 harness 里按 **API 范围**钳制。
`quanta_sim/arm_frame.py` 里有 `gripper_to_api` / `gripper_from_api` 做 SDK↔API。

---

## 7. 目录导航

```
quanta_sim_docker/
├── START_HERE.md              ← 你正在读的
├── REAL_ROBOT.md              实机手册（详细流程、排查表）
├── DEPLOY_NOTES.md            仿真部署实录 + WALL-X 文档核对结论
├── docs_src/                  三份官方文档的纯文本提取
├── evidence_real/             实机 probe 原始 JSON
├── Dockerfile                 镜像（含镜像源与 PATH 修复）
├── docker-compose*.yml
├── keys/                      API key（不进 git）
├── runs/                      少量仿真证据回合
└── workspace/02_projects/quanta_sim/
    ├── quanta_sim/            仿真核心
    │   ├── robot.py           官方 URDF → MuJoCo（G 夹爪会拒绝伪造）
    │   ├── backend.py         URA 环境后端 + 碰撞报告 + 实时渲染
    │   ├── server.py          episode 服务 + /live MJPEG
    │   ├── wallx.py           WALL-X 协议（裸法兰 / RTC / G-H 量程）
    │   ├── real_backend.py    实机后端（路径 B）
    │   ├── real_server.py     实机 episode 服务
    │   └── arm_frame.py       臂坐标系换算（读标定文件）
    ├── ura_integration/       两个集成入口 + vla_act 工具 + 汉化
    ├── harness_bridge.py      路径 A 中继（核心）
    ├── subgoal_planner.py     LLM 子目标（非阻塞）
    ├── robot_probe.py         实机只读体检
    ├── validate_arm_frame.py  小幅动臂验证标定
    ├── arm_frame.py           标定 verify/write/apply
    ├── check_arm_specs.py     URDF vs 官方规格
    ├── compare_fk.py          FK 对照
    ├── analyze_*.py           位姿/基座分析
    ├── run_harness.sh         路径 A 一键
    ├── run_real.sh            路径 B 一键
    ├── install_real_env.sh    实机 venv
    ├── verify_demo.sh         仿真全量验证
    ├── board_check.sh         板子上只读体检
    └── skills/                技能库（planner 按需读取）
```

---

## 8. 建议的继续方向

1. **先跑通路径 A**（`run_harness.sh test` → `start`），这是最快能上场的路线。
2. 在伸直位重测一次臂基座标定，把保留项消掉。
3. 如果要推进路径 B，先做关节限位钳制（SDK 限位 ≠ URDF 限位）。
4. 跑一个回合后看 `harness_bridge.py --record` 录下的 JPEG 和 `chunks.jsonl`，
   这是最直接的调试材料。
5. 官方录制：client 命令加 `--record --bag-name "<短名>"`，包在
   `/home/xr/bagfiles/bags_local/`；用官方 `parse_bag.py` 转视频+CSV。

---

## 9. 已知未完成

- 路径 B 没有在真机上跑完整回合（只验证了连接、读取、坐标系）。
- 三路相机没有从实机取过图（`robot_probe.py --no-capture` 跳过了）。
- RTC 连续模式在真机上未验证（仿真侧 `effective_delay=4` 正常）。
- 官方 X1 Pro 整机 URDF 未公开；`QUANTA_SIM_GRIPPER=g` 会拒绝启动而不是伪造几何。
- 仿真侧的 D1/D2/D3 是排练场景，不是比赛题目。
