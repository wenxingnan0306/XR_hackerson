# 量子一号 Pro 本地仿真排练场（D1/D2/D3）

本目录把官方 URDF、MuJoCo 物理、uni-robot-agent（URA）工具协议和
WALL-X 云端接口接到同一条可运行链路上。目标是黑客松前的**排练**：让
agent/harness 的 Skill、工具调用、动作执行、计分和日志跑起来，而不是
验证量子一号的真实动力学。

当前状态（2026-11-27）：

| 能力 | 状态 | 入口 |
|---|---|---|
| 官方 URDF 导入 MuJoCo | 可用 | `quanta_sim/robot.py` |
| D1 工具分拣（Case 1-3） | 可用，脚本策略 10/10 | `quanta_sim/scenes/d1.py` |
| D2 灯泡旋下（Case 1-3） | 可用，脚本策略 10/10 | `quanta_sim/scenes/d2.py` |
| D3 垃圾袋更换（Case 1-3） | 可用，脚本策略 10/10 | `quanta_sim/scenes/d3.py` |
| URA 环境协议 + 工具调用 | 可用 | `quanta_sim/backend.py`、`quanta_sim/server.py` |
| URA 集成注册（不改上游 checkout） | 可用 | `ura_integration/quanta_bridge.py`、`run_quanta.py` |
| 三路相机（front / left_wrist / right_wrist） | 可用 | `QuantaBackend.capture` |
| MuJoCo 查看器 | 可用 | `viewer.py` |
| Web 图形界面（三路相机 + 按钮） | 可用 | `gui.py` → `http://127.0.0.1:8890` |
| Blender 视觉资产 | 已接入（视觉网格 + 隐藏碰撞代理） | `blender/make_assets.py`、`assets/` |
| WALL-X 握手 + 推理 + 动作执行 | 已验证接口；任务成功率未验证 | `wallx_smoke.py` |
| D1-D3 Case 4-6（位置泛化/干扰/相似物） | 未实现 | — |
| 真实动力学/接触保真 | 未实现（见“保真边界”） | — |

证据索引：[C-QSIM-001] [C-QSIM-002] [C-QSIM-003] [C-QSIM-004] [C-QSIM-005]
[C-QSIM-006] [C-QSIM-007] [C-QSIM-008] [C-QSIM-009] [C-QSIM-010] [C-QSIM-011] [C-QSIM-012] [C-QSIM-013] [C-QSIM-014] [C-QSIM-015] [C-QSIM-016]。

## 1. 快速开始

所有命令都在 `/data/Harness` 下执行，使用独立环境
`.work/quanta-sim-env/bin/python`（Python 3.12，MuJoCo 3.3.2，URA 0.2.0 可编辑安装）。

### 1.1 跑一个脚本化 agent 回合（不需要 LLM）

```bash
.work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/demo.py --task D1 --case 1
.work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/demo.py --task D2 --case 1
.work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/demo.py --task D3 --case 3
```

`demo.py` 会自己启动环境服务、建立 URA `Session`、调用 `move/grasp/release/
capture_scene/finish`，最后打印 `task_success` 和结果目录。它用的是与真实
agent 相同的工具和执行器，只是把 planner 换成了确定性策略。

### 1.2 打开 MuJoCo 查看器（桌面窗口）

```bash
.work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/viewer.py --task D1 --case 1
```

需要 X11/OpenGL。`--seconds 2` 可以自动关闭，便于冒烟测试。查看器默认隐藏第 3 组碰撞代理。

### 1.3 打开 Web 图形界面

```bash
cd /data/Harness
.work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/gui.py --port 8890
```

浏览器打开 `http://127.0.0.1:8890`。界面包含：

- front / left_wrist / right_wrist 三路实时画面（800×600）；
- D1/D2/D3 × Case 1-3 选择；
- “新建场景”“运行脚本策略”“重建/停止”按钮；
- 任务分数、`task_success`、最近工具调用和状态。

GUI 的“运行脚本策略”走真实的 URA `Session`/`ToolClient`/`Executor`，
只是 planner 是确定性脚本；LLM 模式见 1.4。GUI 会自己启动/关闭环境服务。

#### URA 原生 Web monitor

如果想在 **uni-robot-agent 自带的 dashboard** 里看同一个仿真回合：

```bash
cd /data/Harness
.work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/ura_monitor_demo.py   --task D1 --case 1 --keep-open
```

打开 `http://127.0.0.1:8770`。它使用上游的 `LiveMonitor` 和
`RunReader`，显示：

- 运行状态、步数、分数、task_success；
- 三路 `monitor_media` 帧的时间线；
- `trajectory.jsonl` 里的工具调用事件；
- 已保存回合的回放。

dashboard 是**只读**的：启动新回合要重新运行脚本，或使用上面的控制面板。
2026-11-27 的 D1 Case 1 记录（status=success、70 步、10.0）在
`results/ura_monitor_d1.json`。[C-QSIM-013] [C-QSIM-014]

如果端口 8765 被占用（本机已有别的 http.server），默认用 8770；可用
`--monitor-port` 改。

#### 原生 CLI（不经过 run_quanta.py）

一次性安装 venv 内的注册钩子（不改上游源码）：

```bash
.work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/install_native.py
```

之后可以直接使用上游 CLI：

```bash
.work/quanta-sim-env/bin/uni-robot-agent run \
  --integration quanta_sim --env-url http://127.0.0.1:18819 \
  --agent codex --model deepseek-v4.1-flash \
  --provider-url https://api.ikuncode.ai/v1 \
  --provider-profile passthrough.responses \
  --reasoning-effort low --max-turns 10 --tool-return-mode immediate \
  --no-sam3 --task D1 --monitor --monitor-port 8775 \
  --output-dir .work/quanta-runs/d1_llm4
```

这里用的是本机 OpenCode 已配置的 DeepSeek Responses 端点；密钥只通过
`UNI_ROBOT_AGENT_API_KEY` 环境变量传入，不写进仓库。任务 skill 库：

```bash
export UNI_ROBOT_AGENT_SKILLS_DIR=/data/Harness/02_projects/quanta_sim/skills
```

原生回放：

```bash
.work/quanta-sim-env/bin/uni-robot-agent monitor \
  --run-dir .work/quanta-monitor/d1c1_1795749988/session/quanta_sim_tools_1795749990_dc705ec8 \
  --port 8773
```

再次说明：URA dashboard 是**只读**监控/回放；它没有启动新任务的按钮。
原生 LLM 回合是一个任务、一个 agent，不是聊天输入框。实时看 LLM 的
reasoning、tool batch、三路相机和分数用它就够了。

### 1.4 启动环境服务 + 用 URA CLI 跑真实 agent

终端 A（环境服务）：

```bash
cd /data/Harness
PYTHONPATH=/data/Harness/02_projects/quanta_sim \
  .work/quanta-sim-env/bin/python -B -m quanta_sim.server \
  --task D1 --case 1 --run-id d1_cli \
  --output-dir .work/quanta-runs/d1_cli_env --port 18790
```

终端 B（URA CLI；把模型和 provider 换成你自己的）：

```bash
cd /data/Harness
.work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/run_quanta.py run \
  --integration quanta_sim \
  --env-url http://127.0.0.1:18790 \
  --agent codex --model YOUR_MODEL_ID \
  --no-sam3 --monitor \
  --output-dir .work/quanta-runs/d1_agent
```

`--monitor` 会打印 dashboard URL；也可以用
`uni-robot-agent monitor --run-dir .work/quanta-runs/d1_agent` 回放。
`run_quanta.py` 只做一件事：把 `quanta_bridge` 注册到
`_INTEGRATION_REGISTRY["quanta_sim"]`，然后调用上游 `uni_robot_agent.cli.main`。
上游源码没有被修改。

**LLM planner 备注（2026-11-27）**：本机 CLI wrapper 能启动，MCP HTTP 服务
也能就绪；但用本机 Codex SDK 的 `gpt-6.2-sol` 和 `gpt-5.6-sol` 都返回
“session ended without output”（turns=0）。这不是 quanta_sim 工具层的问题，
而是本机 Codex SDK 的鉴权/模型通道没有产出。要用真实 LLM，请按 URA 文档设置
`--provider-url` 和 `UNI_ROBOT_AGENT_API_KEY`（Responses 兼容端点），或使用
`--agent claude_code` 配 Messages 兼容端点。没有配置时，`demo.py` 的脚本化
Session 仍是可复现的基线。

### 1.5 测试 WALL-X 接口

密钥只放在你自己的环境变量里；仓库和日志都不保存密钥。

```bash
cd /data/Harness
set -a; . ./.work/wallx.env; set +a
PYTHONPATH=/data/Harness/02_projects/quanta_sim \
  .work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/wallx_smoke.py \
  --task D1 --case 1 --frames 8 --output 02_projects/quanta_sim/results/wallx_smoke_d1.json
```

`--dry-run` 只请求不执行。默认执行 32 帧 chunk 的前 8 帧。

**坐标约定以官方文档为准**（`x2robot.com/docs/quantax1pro/v1/model-development/wallx-api/`）：
API 的 `position` 是**裸法兰**位姿（米），`rotation_rpy` 是 `[roll, pitch, yaw]`
（弧度，`R = Rz(yaw)·Ry(pitch)·Rx(roll)`），坐标系为「前/左/上」，与本仿真的世界
系同向。本仿真的 TCP site 在法兰前 80.074 mm，所以收发时按该偏移换算
（`wallx.py` 的 `api_to_tcp` / `tcp_to_api`），不再使用早期记录的 217 mm 假设。

夹爪量程按本体：`gripper-g` 为 `0=闭 .. 1.526=开`，`gripper-h` 为 `0=闭 .. 4.6=开`。
仿真侧统一用归一化 0..1，收发时按**策略本体**的量程换算。

> **读这一条**：比赛口径是 G 夹爪（`quanta_x1_pro/gripper-g`），而本仓库的 URDF
> 是 H 夹爪。因为 API 动作点是裸法兰，机械臂位姿可以直接对齐；但夹爪开合量程与
> 抓取几何不同。`vla_act` 的输出里 `gripper_mapping` 会明确写出这个差异，
> `QUANTA_SIM_GRIPPER` 声明仿真硬件（默认 `h`）。这不是等价性结论。

## 2. 目录与架构

```
02_projects/quanta_sim/
  quanta_sim/
    robot.py          官方 URDF -> MuJoCo；TCP site、三路相机、夹爪映射
    kinematics.py     数值 IK（TCP site 到世界位姿）
    backend.py        URA EnvironmentBackend：read_state/step_pose/capture/finish
    server.py         用 URA 的 serve_episode 暴露一个 episode
    scenes/
      common.py       桌子、篮子、垃圾桶、垫圈、碰撞组
      d1.py           D1 场景 + Case 1-3 计分
      d2.py           D2 场景 + 螺纹任务状态 + Case 1-3 计分
      d3.py           D3 场景 + 旧/新袋 + Case 1-3 计分
      wallx.py          WALL-X MessagePack/WebSocket 客户端与 G/H 工装换算
  ura_integration/quanta_bridge.py   URA IntegrationSpec
  run_quanta.py       注册集成并转发到上游 CLI
  demo.py             无 LLM 的脚本化 SDK 回归
  wallx_smoke.py      WALL-X 握手/推理/执行冒烟
  viewer.py           MuJoCo 桌面查看器
  gui.py              FastAPI 本地 Web 控制面板 + 三路相机
  test_quanta_sim.py  5 项本地测试
  results/            成功回合的 native_outcome.json 与 WALL-X 记录
  blender/make_assets.py  Blender 4.2 资产生成（篮子/盒子/胶带/剪刀/钳子/
                          灯座/灯泡/垃圾桶/垫圈/托盘/袋子）
  assets/*.obj        Blender 导出的视觉网格；碰撞仍用 primitive 代理
```

数据流：

```
URA Session / CLI
  -> 工具 move/grasp/release/capture_scene
  -> ToolExecutor
  -> 环境 HTTP 服务（EnvironmentService）
  -> QuantaBackend
  -> MuJoCo（kinematic arms + rigid objects）
  -> TCP site 状态 + 三路 RGB
```

WALL-X 数据流（既可由 `vla_act` 工具走 URA 工具层，也可用 `wallx_smoke.py` 旁路验证）：

```
sim RGB + 裸法兰位姿（米 / rpy 弧度）
  -> JPEG + MessagePack
  -> wss://maas-api.x2robot.com/v1/vla/wallx
  -> 32 帧裸法兰动作（row_dt = 0.0337 s）
  -> 法兰 -> TCP site 偏移（80.074 mm）
  -> QuantaBackend.step_pose
```

RTC（`use_rtc` / `inference_delay` / `prev_action_chunk`）用于把相邻 chunk
接上；`vla_act` 的 `continuous=true` 走这条路径，已验证服务端回
`rtc: {enabled: true, effective_delay: 4}`。

## 3. 已验证结果

`results/` 保留了 URA 回合结束时的 `native_outcome.json`。全部是脚本策略
（非 LLM）的结果；`task_success` 需要 9.5/10 以上。

| 任务 | Case | 分数 | 成功 | 证据 |
|---|---|---|---|---|
| D1 工具分拣 | 1 | 10.0 | 是 | `results/d1_case1.json` |
| D1 工具分拣 | 2 | 10.0 | 是 | `results/d1_case2.json` |
| D1 工具分拣 | 3 | 10.0 | 是 | `results/d1_case3.json` |
| D2 灯泡旋下 | 1 | 10.0 | 是 | `results/d2_case1.json` |
| D2 灯泡旋下 | 2 | 10.0 | 是 | `results/d2_case2.json` |
| D2 灯泡旋下 | 3 | 10.0 | 是 | `results/d2_case3.json` |
| D3 垃圾袋更换 | 1 | 10.0 | 是 | `results/d3_case1.json` |
| D3 垃圾袋更换 | 2 | 10.0 | 是 | `results/d3_case2.json` |
| D3 垃圾袋更换 | 3 | 10.0 | 是 | `results/d3_case3.json` |

WALL-X 冒烟（2026-11-27）：

- 握手成功；服务端 metadata **没有** `model`/`model_version` 字段，只有
  `env=x2robot`、`action_horizon=32`、`row_dt_s=0.0337`。这与官方文档
  写的 `model=wall-x`、`model_version=2610-dualhead-v2` 不一致，已登记。
- 冷启动推理约 5.2 s；预热后约 61-69 ms；每次返回 32 帧。
- 执行 8 帧不报错，但 D1 分数 0：合成图像不在 WALL-X 训练分布内，不能把
  “接口跑通”当成“任务会做”。

## 4. 保真边界（必读）

1. **机械臂是运动学驱动，不是动力学控制。** 每个控制周期把 IK 解直接写入
   `qpos`，不模拟电机、减速器、柔顺和真实碰撞力。物体是真实刚体物理。
2. **夹爪是“吸附式”抓取。** 夹爪闭合时，若 TCP 在物体抓取半径内，物体按
   相对位姿跟随 TCP；释放时恢复自由体。因此抓取成功不代表真实夹爪摩擦
   足够。物体在夹取期间关闭了与机器人的碰撞，避免被运动学手指弹飞。
3. **自碰撞默认关闭。** 机器人几何与场景和物体碰撞；夹爪/远端连杆才与桌面
   碰撞（底座/躯干/轮子在 URDF 里本就与桌沿重叠，开启会产生永久假接触）。
   自碰撞默认关闭，`QUANTA_SELF_COLLISION=1` 可开启。机械臂是运动学驱动，
   MuJoCo 能检测穿透但无法阻挡，`finish()` 里的 `collisions` 字段如实报告。
4. **G 夹爪策略 vs H 夹爪仿真。** 比赛用 `quanta_x1_pro/gripper-g`（旋转夹爪，
   API 范围 0..1.526），本地 URDF 是 H 平移夹爪（TCP 80.074 mm，归一化 0..1）。
   官方文档规定 API 动作点是**裸法兰**，因此臂的位姿可以直接对齐；但夹爪
   量程和抓取几何不同，抓取仍是吸附式代理。`vla_act` 输出里的
   `gripper_mapping` 会显式标注这一点，这不是两种夹爪的等价证明。
   接入实机时以官方 G 模型/实机为准。
5. **D2 螺纹是任务级状态。** 灯泡在“未旋下”时被钉在灯座位置，夹爪绕 z
   的累计转角达到阈值（Case 1: 2π；Case 2/3: 4π）后释放。没有模拟 E27
   螺纹接触、螺距和破损。
6. **D3 袋子是刚性折叠代理。** 新袋是 24 cm 宽的扁盒，靠几何宽度搭在
   23 cm 桶沿上；不是布料/软体。覆盖率的判定是袋体位置，不是真实袋口
   一圈的像素覆盖率。
7. **D1 道具尺寸是临时值。** 没有实测官方道具；盒子、胶带、剪刀、剥线钳
   都是占位尺寸。Case 4-6 的相似物/干扰/位置泛化没有实现。
8. **相机。** front 是外部场景相机（URDF 头部相机在此模型里被外壳遮挡，
   渲染为黑），左右腕来自 URDF 相机 frame；视场角是临时值，内参未标定。
9. **WALL-X 合成图像。** 仿真 RGB 与比赛现场相机差异很大；云端模型的
   输出只能用于接口/时序/动作范围验证，不能用于估计比赛成功率。
10. **视觉网格与碰撞代理分离。** Blender 网格只负责外观；物理仍由
    盒子/圆柱/环形碰撞体计算，碰撞体放在第 3 组并在渲染时隐藏。视觉上
    的圆角、镂空和手柄不代表碰撞形状。

## 5. 关键实现点

### 5.1 TCP 与夹爪

`robot.py` 在 `*_arm_gripper_base_link` 上加了 `*_tcp` site，位置
`[0.080074, 0, 0]`。夹爪归一化开度 `0..1` 映射到 H 电机角
`0..5.717175 rad`；两指按 URDF mimic 比例 `±0.00852694` 平移，最大指间
间隙 `0.0975 m`。`kinematics.solve_tcp` 对这个 site 做最小二乘 IK，多初值
+ 边界约束；工作空间边缘允许最多 35 mm / 0.20 rad 的近似解。

### 5.2 URA 环境协议

`QuantaBackend` 实现：

- `read_state`：双臂 TCP 位姿（wxyz 四元数）、6 关节角、归一化夹爪；
- `step_pose` / `step_joints`：先解双臂再推进 0.0337 s（17 个 2 ms 子步）；
- `capture`：三路 RGB，`has_depth=False`、`has_calibration=False`；
- `finish`：调用场景计分，返回 `task_success` 和 criteria。

URA 的 `EnvironmentService` 负责状态版本、请求序号、动作回执和快照归档；
`demo.py` 用的是真实 `Session`/`ToolClient`，不是自己写的假工具层。

### 5.3 集成注册

`ura_integration/quanta_bridge.py` 只返回一个 `build_simulation_spec`。它不
复制 URA 源码，也不修改 `01_sources/repos/Open-RUA__uni-robot-agent`。
`run_quanta.py` 在进程内把模块放进 `_INTEGRATION_REGISTRY["quanta_sim"]`，
然后调用上游 CLI。由于 CLI 的 episode timeout 会 re-exec 子进程，wrapper
默认注入 `--episode-timeout-s 0`，避免子进程丢失注册。

## 6. 复现实验与检查

```bash
cd /data/Harness
# 5 项单元测试
cd 02_projects/quanta_sim && ../../.work/quanta-sim-env/bin/python -B -m unittest test_quanta_sim -v

# 全量 9 个 case 的脚本回归（每个 1-3 分钟，取决于机器）
for t in D1 D2 D3; do for c in 1 2 3; do
  .work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/demo.py --task $t --case $c
done; done

# 证据校验
python3 -I tools/validate_evidence.py --root .
```

## 7. 已知问题 / 下一步

- 真实动力学控制器：当前运动学臂不能用于增益、力矩、碰撞安全验证。若要
  继续，需要在 Isaac Sim/Lab 或 MuJoCo 中做计算力矩/阻抗控制，并用 G 夹爪
  USD 模型。
- G 夹爪模型：`01_sources/assets/quanta_x1/quanta_x1.usd` 已用 Isaac Sim
  加载并验证旋转指关节；尚未与 MuJoCo 场景合并。
- Case 4-6：需要位置泛化、人为干扰和相似物；当前只做 Case 1-3。
- Blender 资产已接入：`blender/make_assets.py` 生成全部视觉网格，
  `robot.py` 关闭 `discardvisual`，场景用 `add_visual_mesh` 绑定到对应 body；
  碰撞代理在第 3 组隐藏。下一步可把关键物体改成凸包/软体碰撞，或把 G 夹爪
  USD 合并进来。
- WALL-X 的真实任务成功率：需要在比赛现场相机/工装下标定 TCP、夹爪零点、
  相机内参后再测；不能用当前合成图像外推。
