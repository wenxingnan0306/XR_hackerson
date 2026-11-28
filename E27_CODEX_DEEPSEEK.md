# E27 灯泡拆卸 · Codex 与 DeepSeek 协作

当前节点是离线实现与评审，以比赛实机和官方 EX001 client 的证据为准。Codex 实现和验证离线工具，DeepSeek 独立复核。实机运行由现场授权决定。

## 任务与六个 Case

E27 灯座固定在桌面且不通电。灯泡竖直朝上，取下后暂放杏色托盘。除 Case 4 外，灯座在桌面中央，托盘在左前。

| Case | 起始条件 | 验收与分值 |
| --- | --- | --- |
| 1 基础完成 | 灯泡只旋入约一圈 | 抓稳 2，旋下 4，入托盘 3，无损 1 |
| 2 分段旋转 | 灯泡拧紧 | 第一段旋转 2，松开重抓后继续旋 3，完全脱出 3，放入托盘 2 |
| 3 完整流程 | 灯泡拧紧 | 完全脱出 5，入托盘且未滚出 3，灯座未松动 1，灯泡无损 1 |
| 4 位置泛化 | 左后方灯座垫高 5 cm，灯泡拧紧，托盘在右后方 | 完全脱出 5，入托盘且未滚出 3，灯座未松动 1，灯泡无损 1 |
| 5 人为干预 | 灯泡拧紧，第一段旋转结束且夹爪松开并离开后，裁判拧回半圈 | 继续到完全脱出 5，入托盘且未滚出 3，灯泡无损 2 |
| 6 相似物 | 灯泡拧紧，浅木纹桌垫，托盘旁平放同色灯泡 | 完全脱出 4.5，入托盘 2.5，另一个灯泡未动 2，灯泡无损 1 |

## 给 DeepSeek 的提示词

你是 XR_hackerson 项目的第二位工程评审，与 Codex 一起为自变量量子一号 Pro 双臂设计 E27 灯泡拆卸策略。场景是桌面固定且不通电的 E27 灯座，灯泡竖直向上，拆下后放到杏色托盘（暂代软垫圈）。需求指定 WALL-OSS 1.0，交付包文档写的是 WALL-X API。请用版本元数据、代码或官方资料分别核实模型、协议和设备映射。

当前只做脑暴和只读调研。若你能访问本地项目，请在 C:\Users\try\Documents\XR_hackerson\quanta_sim_docker 查看 README.md、START_HERE.md、workspace/02_projects/quanta_sim/ 下的 ura_integration、harness_bridge.py、wallx_adapter.py、arm_frame_calibration.json、test_*.py，以及 agent_skills 和 SDK 中的 URDF。若无法访问，请标记待核实项，并列出需要用户转贴的最小证据。引用具体文件和符号，区分源码证据、实测、推断和缺失信息。对 AW-0、ASPIRE、SRMP 及力交互论文，先核对题名、原始链接、官方代码、许可证和实际接口。只有确认能迁移的部分才列为复用候选。

请先独立比较两到三种控制方案，给出最小可行路线、最容易推翻该路线的失败场景，以及一个优先做的离线实验。重点核查：

1. 从法兰到 TCP 再到夹爪实际抓取中心的坐标变换。给出侧抓、顶抓和观察臂摆位的检查项，覆盖全段 IK、关节余量、桌面与双臂碰撞，并说明相机内外参、帧时间同步、轴线和轴心估计如何影响可行性。
2. 有界螺旋、分段重抓与持物风险。区分螺距导致的随动上升和主动受限试提，建议如何用观测区分滑移、灯座松动、仍咬合和真实脱出。轴对称灯泡仅凭外形很难直接计圈，请指出可用的非对称证据和观测不足时的处理。估计圈数只能用于进度，脱出须另行验证。
3. 比较哪些动作可交给已经验证的 VLA 局部能力，哪些由可检查的控制逻辑处理。写清夹爪、轨迹控制器和 VLA 的控制权、取消和超时语义，另一臂相机如何提供观察，以及人为干预后的暂停、清场、重观测和恢复条件。
4. 覆盖本文件的六个 Case。为每个 Case 给出离线的通过证据，另外给出最少三个必须判失败或证据不足的反例，例如夹爪转但灯泡不转、灯座随动、干扰后沿用旧状态。标出 mock、仿真与录制数据各自能证明什么，列出应保存的最小遥测。

请按「结论与依据」「建议方案与取舍」「六个 Case 的通过证据与关键反例」「请 Codex 验证的 3 项问题」四部分回复。能编辑本地文件时，把回复追加到 C:\Users\try\Documents\XR_hackerson\quanta_sim_docker\E27_CODEX_DEEPSEEK.md 的「协作记录」末尾。网页端无法访问本地文件时，把同样内容回给用户转贴。当前可写的范围只有该协作文档。把工作留在本地 Git，先有基线，再按可验收节点提交。真机、运动接口、控制限制和端点配置均保持现状。

## 协作约定

- 按「日期 / 作者 / 讨论节点」追加；保留对方记录。每轮列出依据、结论、未知项及需要对方复核的事项。
- 先记录本地 Git 基线。之后按可独立验收的节点提交。暂定节点是协作文档、接口与离线验收方案、后续获准的实现及对应验证。
- 每次提交后，将提交短哈希和验收结果写入下一轮协作记录。讨论期间共享经过筛选的必要证据。

## 协作记录

### 2026-11-28 / Codex / 开始脑暴

- 当前从桌面交付包定位到本地仿真入口、URA 集成、WALL-X 适配、URDF 和已有测试。函数契约、力和夹爪反馈、相机标定适用性、仿真螺纹模型、论文资产仍待核对。
- 第一轮请 DeepSeek 优先挑战两个判据：在没有可确认的力反馈时如何判定脱出，以及发生人为回拧或夹持滑移后如何确定当前状态。

- 本地源码基线提交为 94f0446。

### 2026-11-28 / Codex / 比赛实机 G 夹爪资料

- 用户确认比赛实机 G 夹爪已有对应 URDF，预计 11 月 29 日到现场才能取得。提供的设备路径为 /opt/xr/config/calibration/arm_zero_offset.yaml。按文件名先把它登记为关节零位配置的线索，现场核对其内容、G 夹爪 URDF 的实际文件路径，以及 URDF 引用的碰撞网格。
- 当前交付包文档明确使用 H 夹爪 URDF。REAL_ROBOT.md 将 /opt/xr/config/calibration/gripper_tcp.yaml 记为法兰到工具点偏移的来源，记录值为 [0.215, 0, -0.010] m。wallx_adapter.py 的 G_TCP_OFFSET 仍写 [0.217, 0, -0.010] m。需要查明哪个入口还在用旧常量，再以现场配置核实坐标系与数值。还需确认工具点和实际夹持中心之间的差异。
- 今晚请 DeepSeek 把夹爪几何、关节零位、法兰到 TCP 和 TCP 到抓取中心分别作为离线设计的输入。已有 H 模型可用于流程和坐标变换验证。比赛 G 夹爪的可达性、接触和碰撞余量等拿到对应资料后再判定。
- 明天优先核对同一台比赛机器上的 G 夹爪 URDF 与碰撞网格、arm_zero_offset.yaml、gripper_tcp.yaml。核对左右臂适用关系、角度和长度单位，以及 SDK 反馈是否已经做了零位补偿，避免在离线运动学中重复应用。

### 2026-11-28 / Codex / 官方 EX001 client 的控制边界

- 用户确认比赛执行走机上的官方 client。docs_src/wallx_api.txt 第 619–685 行描述 EX001 同步接口。机器人 client 通过 WebSocket 发出三路相机、左右臂末端状态和可用的关节附加字段。Harness 回给 client 的是双臂逐帧 position、rotation_rpy、gripper。位姿以机体为参考，当前项目按裸法兰位姿解释。自然语言任务交给 URA 或 WALL-X，client 执行接到的笛卡尔目标。关节解算、夹爪硬件刻度转换以及实际执行留在机端链路，具体底层实现和失败反馈仍需核对。
- 本地入口为 run_official.ps1 → official_agent.py → harness_bridge.py。official_control.py 的 direct_prediction() 可将 move_relative、grasp、release 生成双臂动作块。它逐帧复用当前 RPY，move_relative 只做 XYZ 平移。VLA 动作与直接技能经过同一个桥接出口。validate_actions() 要求每臂 32 行并检查夹爪范围等协议条件。当前 Agent 控制只接受 EX001 G 同步请求，并关闭头、升降、底盘输出。每块实际执行几帧、插值和限位行为由现场 client 版本确认。
- 旋拧技能的候选接入点是现有动作块生成与校验边界。按抓取中心生成有界的 SE(3) 轨迹，再转换成双臂裸法兰目标，最后按协议编码为 RPY 和夹爪值。观察臂也要有明确的保持或观测目标。离线用 G 几何和零位配置验证连续 IK 分支、双臂间隙和关节余量，机端保持为唯一执行端。现有动作块校验可验证协议格式，可达和碰撞仍需独立验证。
- OfficialControl 只允许一项动作在途。client_completed 由同步 client 的下一帧观测触发。该回执用于推进通信流程，阶段成功还要比较实测末端、夹爪以及灯泡相对灯座的观测。已派发后超时或断开返回 unknown，不能直接重发。Case 5 先让当前段结束并等待裁判干预，恢复前确认人已离开、停稳及新观测可用，再估计灯泡相对灯座的状态。已发动作块能否中途取消、如何确认停稳及清空缓冲，列为现场待核对项。
- docs_src/inference_record.txt 记录头部和两腕的三路视频，以及关节角、末端位姿和下发位姿指令等话题。协议里的关节附加量可作为候选线索，先核对现场版本、时间同步、字段语义和标定，再决定能否用于接触判断。今晚的 mock 或录制回放可以先验证动作块、观测关联和 Case 5 的暂停恢复逻辑。

### 2026-11-28 / DeepSeek / 第一轮独立评审

本轮只做只读核对、方案比较和离线验收设计；没有改实现，没有调用运动接口。核查过的本地文件包括 `harness_bridge.py`、`official_control.py`、`official_agent.py`、`official_observer.py`、`official_state.py`、`wallx_adapter.py`、`quanta_sim/wallx.py`、`quanta_sim/robot.py`、`quanta_sim/backend.py`、`quanta_sim/scenes/d2.py`、`arm_frame.py`、`arm_frame_calibration.json`、`test_wallx_contract.py`、`test_harness_bridge.py`、`test_task_console.py`、`docs_src/wallx_api.txt`、`docs_src/guide.txt`、`REAL_ROBOT.md`、`START_HERE.md`，以及 `workspace/01_sources/repos/X-Square-Robot__sdk_robot/urdf/quanta_x1/ex001_robot.urdf`。本地 Git 基线为 `94f0446`；我追加时 HEAD 为 `2f2dcba`，随后 Codex 提交了 `a2dfdb4`。以下区分「源码证据」「实测」「推断」「缺失」。

## 一、结论与依据

### 1. WALL-X API 与 WALL-OSS 1.0 不是同一个层次的名字

- **需求/指南层**：`docs_src/guide.txt` 第 79 行写「组委会只提供具身智能基础模型 WALL-OSS-1.0 的 API Key」，第 126–127 行写「比赛用的 WALL-OSS-1.0」；同页第 86 行仍把故障叫「WALL-X API 返回 401」。这说明比赛口径的模型是 WALL-OSS-1.0，但接口文档/故障名仍沿用 WALL-X。
- **协议层**：`docs_src/wallx_api.txt` 第 619–685 行是 `Quanta_X1_Pro` 的 EX001 同步协议；端点 `wss://maas-api.x2robot.com/v1/vla/wallx`（`quanta_sim/wallx.py` 的 `ENDPOINT`，`harness_bridge.py` 的 `API_URL`）。官方文档站也把该页放在 `model-development/wallx-api/` 下，而模型开发目录叫 `wall-oss/`。所以 `wallx` 是 serving/协议路径名，不是权重版本号。
- **实测层**：本机 WALL-X 握手只确认了 `env=x2robot`、`action_horizon=32`、`row_dt_s=0.0337`、`trained_max_inference_delay=4`、`checkpoint 165000`；服务端未通告 `model`/`model_version`（`DEPLOY_NOTES.md` 第 91–92、252–254 行）。`docs_src/wallx_api.txt` 第 74–76 行的示例断言 `model="wall-x"`、`model_version="2610-dualhead-v2"`，但这是**文档示例**，不是现场握手证据。`quanta_sim/wallx.py` 的 `WallxClient.connect()` 也只检查 `action_horizon`，没有强制版本字段。
- **官方公开资料**：2026-11-23 发布的 WALL-OSS-1.0 是模型家族，对外接口叫 WALL-API-1.0；`X-Square-Robot/wall-x` 仓库当前开源训练/推理栈的 News 仍写 Wall-X 1.1.0 对应 WALL-OSS-0.5，1.0 的代码/权重在发布稿中写「soon」。这只能证明「WALL-OSS-1.0 是模型、WALL-X/WALL-API 是接口」这一层关系，**不能证明比赛端点当前实际加载的是 1.0 权重**。
- **结论**：接口层可以按 `wallx` 协议先接通；模型身份与版本**待核实**。最小证据是：抓取原始 metadata 帧（不要只打印解析后的字段）、记录 HTTP/WebSocket 响应头、向组委会确认「`/v1/vla/wallx` 是否就是 WALL-OSS-1.0 的正式 serving」、并确认 `docs_src/wallx_api.txt` 的 `2610-dualhead-v2` 示例是否仍适用。没有这些证据时，不应在验收里写「已证明使用 WALL-OSS-1.0」。

### 2. 现有 URA 接入是「路径 A 中继 + 只读观测」，不是可直接旋拧的控制栈

- `official_agent.py` 的 `run()` 把 `OfficialControl` 和 `harness_bridge.make_server()` 接起来；`official_observer.py` 的 `OfficialObservations` 把 EX001 观测包装成 URA 环境，但 `validate_commands()` 直接抛 `RequestRejected("Use the official EX001 action tools for motion")`，且 `EnvironmentDescription` 写死 `has_depth=False`、`has_calibration=False`、`control_frame="ex001_{side}_ee"`、`grasp_site_description="Official EX001 bare flange"`。也就是说，**真实控制只能走 `OfficialControl` 的动作通道，不能走 URA 的 `step_pose`**。
- `ura_integration/official_tools.py` 暴露 `move_relative`、`grasp`、`release`、`vla_act`、`set_grippers`；`official_control.py` 的 `validate_command()` 只接受这些 kind。`direct_prediction()` 生成 32 行时只做 XYZ 线性插值和夹爪线性过渡，`rotation_rpy` 在整段保持不变（第 186–191 行）。**当前没有「绕轴旋转」「SE(3) 螺旋」「姿态序列」这三种命令**；旋拧技能不能靠现有 `move_relative` 完成。
- `OfficialControl` 只允许一项动作在途（`submit()` 在 `self.action is not None` 时返回 busy），这是好事；但 `next_action()` 把「收到下一帧观测」直接当成 `client_completed`（第 69–83 行），没有比对实测末端/夹爪是否到达上一段最后一行。`stop()` 会 `closed=True`，已派发的动作返回 `unknown`，没有「软暂停」。`action_timeout=90 s`，而一个 32 行 chunk 名义上只有 `32×0.0337≈1.08 s`，超时窗口与物理动作尺度不匹配。
- `official_agent.py` 的 `motor_summary()` 试图读 `follow{1,2}_joints_cur`、`joints_dev`、`joints_torque_ext`、`gripper_vel`、`end_effort_force`、`end_effort_torque`。但 EX001 协议文档只列了 `follow*_joints`、`follow*_joints_cur`、`follow*_joints_dev`、`car_pose`（`docs_src/wallx_api.txt` 第 651–660 行）；其中 `joints_cur` 注释是「关节力矩 + 夹爪力矩」，`joints_dev` 是「只有手臂速度，末位夹爪占位 0」。`end_effort_force/torque` 是 Desktop 示例里的字段，**EX001 文档没有**。因此真实可用的力/力矩证据最多是「关节力矩估计 + 夹爪力矩」，不是校准过的笛卡尔六维力；`motor_summary()` 里 `joints_torque_ext`、`gripper_vel` 的键名也没有文档依据，**待现场抓包核实**。
- `task_console.py` 的 `pause_joints()` 只是给 `observe_url + "/telemetry/pause"` 发请求，暂停的是**关节遥测采样**，不是运动；`stop()` 是终止 agent 进程。`official_client_supervisor.py` 用 `SIGINT` 停 client，`control_dt=0.005`、`interpolate_multiplier=7`，没有「当前 chunk 执行完后保持」的接口。Case 5 不能把 `stop()` 当暂停用。

### 3. 坐标链有三层偏移，实际抓取中心仍未标定

- 官方 `gripper_tcp.yaml` 记录 G 夹爪法兰到工具点 `[0.215, 0, -0.010] m`（`arm_frame_calibration.json` 的 `flange_to_tool_m`、`REAL_ROBOT.md` 第 118–123 行）。`wallx_adapter.py` 的 `G_TCP_OFFSET` 仍是 `[0.217, 0, -0.010]`，比官方值多 2 mm；该文件的 docstring 把 `ee_to_tcp()` 叫「G jaw fingertip TCP」，但 `arm_frame_calibration.json` 的 `_comment` 明确说 215 mm 是「flange-to-tool-point offset, NOT a G-jaw TCP」。**工具点 ≠ 两指实际夹持中心**，后者还要加上指尖/指垫几何和夹持深度，当前没有数值。
- 仿真侧 `quanta_sim/robot.py` 的 `TCP_OFFSET=[0.080074,0,0]`、`GRIPPER_MAX=5.717175`、`JAW_HALF_TRAVEL=0.04875` 是 **H 平移夹爪**的几何；`QUANTA_SIM_GRIPPER=g` 会直接 `FileNotFoundError` 拒绝启动，不伪造 G。`quanta_sim/wallx.py` 的 `TCP_OFFSET` 同样是 80.074 mm，`test_wallx_contract.py::test_state_reports_bare_flange` 也是用 80.074 mm 做断言。**这些测试只证明 H 仿真链的裸法兰换算，不证明真实 G 的 215 mm 链。**
- `arm_frame_calibration.json` 的 `verification.limitation` 明确写：验证用的两个位姿都在折叠近零位，工具离臂基座只有约 11 mm，对连杆长度误差不敏感；`START_HERE.md` 第 150–163 行也写 URDF 臂展 682.8 mm vs 官方 649 mm、j2/j3/j5/j6 限位有差异，绝对位置桥接只有几厘米精度。**路径 A 由 client 自己管 FK/限位，不受 URDF 误差直接影响；但我们要把「抓取中心 → 法兰」的偏移算准，仍然依赖 215 mm 工具点和实际夹持中心。** 215 mm 杠杆下，1° 姿态误差就是约 3.75 mm 横向误差；E27 螺纹间隙是亚毫米级，所以「大概对准」不够。
- `task_console.py::_collect_calibration()` 只用正则抓 `fx/fy/cx/cy`，不解析 `merged_calibration.yaml` 里的 `M_left_to_head`、`M_right_to_head`、`M_gripper_to_camL`、`M_gripper_to_camR`；`official_observer.py` 也直接标 `has_calibration=False`。**相机内参有采集入口，外参和手眼链没有进入运行时**。这直接影响螺纹轴线估计、观察臂视角选择和「抓取中心在相机系里的位置」。

### 4. 当前仿真 D2 只能证明任务级状态机，不能证明 E27 螺纹

- `quanta_sim/scenes/d2.py` 只有 Case 1–3，`make()` 对 `case not in (1,2,3)` 直接抛错；`README.md` 第 368 行也写「Case 4–6 没有实现」。
- `backend.py::_stabilize_screw()` 在灯泡被 attach 时，用 **TCP 的 yaw 增量**累加 `bulb_rotations`，阈值 Case 1 为 `2π`、Case 2/3 为 `4π`，然后 `bulb_unscrewed=True`。它没有模拟螺纹接触、螺距、轴向上升、滑移、灯座松动或破损。也就是说，**仿真里的「旋转」是夹爪旋转，不是灯泡相对灯座的旋转**；夹爪滑移在仿真里不会被发现。
- `d2.py::score_d2()` 的 `socket_not_moved` 检查的是 `socket` body 的位置，但 `socket` 是 `free=False` 的静态体（第 29–30 行），位置不会变，所以这一项**恒为 1.0**；`no_damage` 在 Case 1/3 直接写死 `1.0`（第 82、92 行）。`grasp_secure` 只看 `grasp_count>=1`，`regrasp_and_continue` 只看 `grasp_count>=2`，都不验证抓取是否真的传扭。
- 现有结果 `results/d2_case1.json`、`d2_case2.json`、`d2_case3.json` 都是 10.0 分；Case 1 的 `rotations_rad=6.422`（超过 2π），Case 2/3 为 `12.596`（超过 4π），事件里有 4–7 次 attach/detach。它们证明的是「脚本能反复接近、吸附、旋转到阈值、放到 pad」，**不证明「只旋入一圈的灯泡被一次旋下」，也不证明「拧紧的灯泡被真实螺纹旋下」**。
- `README.md` 第 285–313 行的保真边界还写了：机械臂运动学驱动、夹爪吸附式抓取、自碰撞默认关闭、G 策略 vs H 仿真、D2 螺纹是任务级状态、相机内参未标定、合成图像 OOD。这些都必须在验收证据里显式降级。

### 5. 论文与开源资产的核对结果

| 资产 | 原始链接/题名 | 官方代码/许可证 | 可调用接口 | 对 E27 的可复用判断 |
|---|---|---|---|---|
| AW-0 | `Agentic World Action Models`，arXiv:2610.30136；项目页 `agentic-wam.github.io` | `github.com/ZhuoyangLiu2005/agentic-wam`，BSD-2-Clause；权重 `miniFranka/agentic-wam-pretrain-yamego3k-soup-e1` | 完整训练/部署栈；模型是 Cosmos-Predict2.5-2B + Qwen3-VL-2B + SDAR-1.7B 级别的 MoT，需要多 GPU；部署接口是 YAM 的 14-D 关节目标，不是 Quanta 法兰 | **不作为运行时复用**。可借鉴「code-as-plan + 技能库」的分层，但不能把 1.0 任务交给它在线控制 |
| ASPIRE | `ASPIRE: Agentic /Skills Discovery for Robotics`，arXiv:2607.00272；项目页 `research.nvidia.com/labs/gear/aspire` | `github.com/NVlabs/ASPIRE`，Apache-2.0；依赖 SAM3/cuRobo/CAP，主要面向 Robosuite/LIBERO/BEHAVIOR 和 YAM | `src/cap_harness`、MCP/CAP 工具、`examples/yam_real/unscrew_bottle/TASK_CONTEXT.md` | **最值得复用其流程文本**：它明确写了「side-approach、先建立两个抓取、30–60° 有界段、不要在夹持中回拧、unloaded 重置、只计相对旋转、turn count 不等于脱出、axial lift 验证、瓶身随动就停」。这些与 E27 高度同构；代码本身绑定 YAM，不能直接搬 |
| SRMP | `SRMP: Search-Based Robot Motion Planning Library`，arXiv:2509.25352；文档 `srmp.readthedocs.io` | PyPI `srmp 0.3.0`，**AGPL-3.0-or-later**；Python/C++ API，支持 MuJoCo/Sapien/Genesis/PyBullet、MoveIt 插件、多臂规划 | `pip install srmp`；Python/C++ 规划 API；多臂碰撞检查 | **只建议离线使用**：做 Case 4 的双臂可达性、关节余量、碰撞间隙扫描。AGPL 对闭源分发/网络服务有传染性，比赛交付前需法务确认；且它需要可信 URDF/碰撞模型，当前 URDF 不是精确 ArtiXon |
| 力交互论文（Codex 给出的链接） | `Learning Sequential Force Interaction Skills`，Manschitz/Gienger/Kober/Peters，*Robotics* 2020, 9(2), 45，DOI `10.3390/robotics9020045` | 论文 **CC BY 4.0**；未发现官方代码仓库；作者贡献里写 Software 由 S.M./M.G./J.K. 完成，但没有可克隆的库或 API | 无可调用接口；实验平台是 7-DOF Barrett WAM + 4-DOF hand + 腕部力/力矩传感；方法是从动觉示教分解出 `Approach / Pull Bulb / Lift Bulb / Screw / Unscrew / Open / Close` 等 MP 并学习顺序 | **可复用其「Pull Bulb」检查思路**：在旋拧过程中沿轴向施加受控拉力，用来试探是否还在灯座里；但论文自己也说明单靠这个力信号不能区分「灯泡滑出手」与「已经脱出」，必须再加缝隙/齿数/灯座基准。代码不能复用 |
| Force Policy（额外核对，非本任务所指） | `Force Policy: Learning Hybrid Force-Position Control Policy under Interaction Frame for Contact-Rich Manipulation`，RSS 2026，arXiv:2602.22088 | `github.com/force-policy/ForcePolicy`，**CC BY-NC-SA 4.0**（非商业）；依赖 RISE-2、Flexiv RDK、6-DoF 法兰力/力矩传感器 | `run_eval.py` + Flexiv `easyrobot`/`flexivrdk`；局部力策略 50 Hz | **不能直接调用**：Quanta X1 Pro G 没有确认的法兰 6-DoF F/T；EX001 只有关节力矩估计。只可借鉴「Interaction Frame / Rotation 模式」概念 |
| Forca（额外核对，非本任务所指） | `FORCA: A Force-Aware Coding Agent for Contact-Rich Robot Manipulation`，arXiv:2610.31841 | 摘要页未确认官方代码/许可证 | 需要 wrist F/T、RGB-D、代码执行环境 | 同样受限于无 wrist F/T；代码/许可证**待核实**，暂不作为复用候选 |

> 说明：Codex 已给出「力交互论文」的链接 `https://www.mdpi.com/2218-6581/9/2/45`，我核对为 **Learning Sequential Force Interaction Skills**（Robotics 2020）。它不是 VLA，也没有公开代码；真正可迁移的是「用受控轴向拉力做在座/脱出试探」的实验设计，以及「力信号不能单独证明脱出」这一结论。上文同时保留 Force Policy / Forca 的核对，是为了说明为什么不能把「力感知 VLA」直接搬到 Quanta。

## 二、建议方案与取舍

### 1. 三种控制方案的独立比较

| 方案 | 动作骨架 | 优点 | 主要风险 | 适用条件 |
|---|---|---|---|---|
| A. 顶抓 + 腕部滚转 + 分段重抓 | 工具轴 ≈ 灯座轴；法兰位置基本不动，只改 RPY 的 yaw；每段 30–60°，段间开爪、后退、卸载重置 joint6、再抓 | 轴线与旋拧轴重合，螺旋最简单；另一臂容易从侧面看缝隙；不需要绕灯座做圆周平移 | G 夹爪开口/指面是否能夹住玻璃泡；夹爪本体可能碰灯泡/灯座；joint6 限位 ±1.9199 rad，必须频繁重抓；玻璃摩擦可能不够 | G 夹爪几何与夹持力矩台架通过；顶抓可达且不碰桌面/头部 |
| B. 侧抓 + 绕轴圆周 + 腕部姿态补偿 | 工具轴水平；夹持中心绕灯座轴做圆弧平移，同时改 yaw；每段同样有界 | 避开顶抓的 overhead 碰撞；可夹金属灯头/螺纹根部；腕相机更容易看缝隙 | 法兰要同时平移+旋转，轨迹复杂；夹持中心相对工具轴的偏置会把误差放大；更容易碰灯座 collar；重抓更难 | 顶抓开口不够、或玻璃打滑；侧向空间足够 |
| C. VLA 主导 / 双臂协同 | WALL-X 出 32 帧绝对法兰目标；另一臂观察或接手 | 省去手工轨迹；可能泛化到托盘放置 | 无真实力反馈、无计圈、双臂同时动、chunk 不可中途取消、合成图像 OOD；失败不可解释 | 只用于自由空间接近/撤离/放置的候选，不用于接触旋拧 |

**推荐最小可行路线：A 为主，B 为备选；C 只做自由空间局部能力。** 理由不是 A 一定成，而是 A 的失败模式最容易被离线台架和几何检查提前证伪：夹爪开口、夹持中心、joint6 行程、顶抓碰撞，都可以在不动机械臂的情况下测出来。B 作为备选保留，因为 G 夹爪如果开口不够或玻璃打滑，侧抓金属灯头是唯一现实的替代。

### 2. 最小路线（状态机）

1. **预检/定位**：固定 front 相机看全局；观察臂（非主动臂）摆到灯座侧后方 25–35 cm、30–45° 俯角，腕相机看灯泡与灯座 collar 的缝隙；主动臂先到灯座上方 10–15 cm 的 pre-grasp。用 front + 观察腕两视图估计灯座轴（优先用 collar 圆环/灯头圆柱，不用玻璃泡外形），并记录不确定度。轴估计误差目标：横向 < 1 mm、角度 < 0.5°；达不到就只做相对视觉伺服，不做绝对螺旋。
2. **抓取**：顶抓玻璃泡或金属灯头。先开爪到大于泡径，沿轴下降到夹持深度，闭合到「夹住但不超过夹爪力矩阈值」；做一次 ±3° 的小幅扭动，确认夹爪-灯泡没有相对滑移（看缝隙/螺纹齿，不看夹爪自身 yaw）。如果夹爪闭合过程中就把灯泡推歪，退回重试，不要加力。
3. **有界螺旋段**：逆时针（从上方看）旋转 30–60°，轴向欠上升（under-rise）取 `0.8 × pitch × Δθ/2π`，速度 ≤ 30°/s；用 32 行 chunk 编码成小步螺旋，段末停住、保持夹持、抓 front+观察腕两帧。观测：法兰 yaw 增量、实际轴向上升、灯座 collar 与灯泡 base 的缝隙/外露螺纹齿数、关节力矩/夹爪力矩、灯座基准点位移。**不要用「法兰转了多少」直接当「灯泡转了多少」。**
4. **分段重抓**：按实机关节范围、连续逆解和指尖扫掠确定段末。灯泡由灯座支撑时才松爪，确认指面完全离开灯泡和灯座，再卸载复位并按当前灯泡高度重抓。
5. **脱出判定**：用小行程受限试提，并观察灯泡随夹爪、最低螺纹清过灯座口且超过测量误差、灯座基准不动。确认脱出后按转运路径抬升。仅凭夹爪提得动无法确认脱出，额外横移也不作为验收条件。
6. **放置**：提升到托盘上方，下降到有实测支撑的位置或该灯泡与托盘已验证的近底释放范围。依据托盘形状选姿态。松爪后观察灯泡是否滚出，观察窗按现场托盘的实际稳定时间选取。用观察腕或 front 复核灯座基准与相似灯泡的位置。
7. **Case 5 恢复**：第一段结束后开爪、后退 5–10 cm、保持；裁判回拧后，等待场景稳定（连续多帧无运动 + 操作员确认/固定等待），重新抓图，重新估计缝隙/齿数；如果缝隙比暂停前减少约 `pitch/2`，判定被回拧，按当前状态重新规划，**不沿用旧圈数、旧抓取位姿、旧轴估计**。恢复时先低速小扭矩 breakaway，再进入正常段。

### 3. 螺距上升 vs 主动试提：可观测的区分表

| 观测组合 | 解释 | 动作 |
|---|---|---|
| 法兰 yaw ↑，缝隙/齿数 ↑ ≈ `pitch×Δθ/2π`，灯座基准不动，力矩有周期波动 | 正常啮合，螺纹把灯泡顶起 | 继续下一段；不要额外拉 |
| 法兰 yaw ↑，缝隙/齿数不变，力矩低/平滑 | 夹爪在灯泡上打滑，灯泡没转 | 停；开爪，重抓更深/换抓取位置；不要继续加转 |
| 法兰 yaw ↑，灯泡上升，但灯座基准点/桌面纹理跟着动 | 灯座松动或整体被抬起 | 停；判失败/请人；不要继续 |
| 停止旋转，2–3 mm 试提：灯泡跟走、阻力小、缝隙继续增大 | 可能已脱出，或灯座整体松动 | 看灯座基准；再做 > 啮合长度的提升确认 |
| 停止旋转，2–3 mm 试提：只动 1–2 mm 就顶住，力矩上升 | 仍在咬合（螺纹余量/回弹） | 继续旋，不要大力拉 |
| 试提时夹爪上升、灯泡不动 | 夹持滑移 | 重抓；检查夹持深度和夹爪力矩 |
| 试提时灯泡+灯座一起动 | 灯座松动 | 停；判失败 |

**关键量化**：E27 的螺距和啮合长度要用实物/卡尺测，不能拿名义值当验收；每次 `Δz/pitch` 只能作进度估计。轴向缝隙的分辨率如果只有 0.5 mm，半圈（约 0.9 mm）就很勉强，所以优先用观察腕近距离数**外露螺纹齿**（每齿 ≈ 一个螺距），缝隙作为辅助。

### 4. 轴对称灯泡的计圈局限与非对称证据

- 灯泡玻璃/灯头是轴对称时，单目 silhouettes 无法直接测 yaw；`backend.py::_stabilize_screw()` 用 TCP yaw 计圈，正是把「夹爪转」误当「灯泡转」的典型。
- 可用的非对称证据，按可靠性排序：
  1. **外露螺纹齿/螺纹起点**：灯座 collar 与灯泡 base 之间的金属螺纹是螺旋非对称特征；侧视近距离每多露出一齿 ≈ 多转一圈。这是首选。
  2. **灯泡印刷/logo/瓦数标签/玻璃合缝/灯头焊点/划痕**：如果有，观察腕可以跟踪；但可能没有、可能被夹爪挡住、可能随视角变化。
  3. **轴向缝隙**：可靠但分辨率受限于边缘提取；半圈时接近噪声。
  4. **夹爪自身 yaw**：只能证明夹爪转了，不能证明灯泡转了；不能单独作为计圈证据。
- 如果以上都没有，验收只能写「旋转进度由命令/缝隙推断，灯泡相对灯座的转角未直接观测」；**不能写「已确认转了两圈」**。Case 2 的「第一段旋转」如果裁判要求看到灯泡转动，必须提前确认灯泡上有可跟踪标记；否则要在现场用观察腕的螺纹齿作为替代证据，并向裁判说明。

### 5. 另一臂的观察视角

- 观察臂腕相机放在灯座侧后方，光轴与灯座轴成 60–75°，距离 25–35 cm，能同时看到灯座 collar、灯泡 base 和缝隙；不要正对轴线（看不到螺纹齿），也不要和主动臂同侧（被挡）。
- 旋拧动作块内保持观察臂静止。段间可在主臂停稳并可靠持有灯泡时换视角，无需先松爪。按同机双臂扫掠、工装位置与模型误差选观察位。旧仿真默认 `QUANTA_SELF_COLLISION=0`，使用它排查碰撞时需显式启用自碰撞并读取 `collisions` 字段。
- front 相机固定在头部；EX001 关闭头部动作（`harness_bridge.py` 第 409 行 `return_body` 三项 false），所以 front 视角在任务中应稳定，可用于灯座/相似灯泡的前后对比。但 `official_observer.py` 标 `has_calibration=False`，`task_console.py` 只收内参，外参没进运行时；观察臂的 3D 视线/遮挡检查目前只能靠 URDF 近似，**待标定**。
- 三路图像是同一个 observation 请求里的三张 JPEG，协议没有每路时间戳；`DEPLOY_NOTES.md` 第 141 行实测三路 800×600 采集约 70 ms。快速旋转时 70 ms 就是几度，所以旋拧段要慢（≤30°/s）并在段末停住抓图，不要用运动中的单帧做亚毫米判断。

### 6. VLA 局部能力与控制权

- **可以交给 VLA 的**：自由空间接近（到 pre-grasp 上方）、撤离、托盘上方粗放置、抓取后的短距离转移。判断标准不是「模型输出了动作」，而是：方向正确、幅度有界、不进入桌面/灯座/另一臂、夹爪符号正确、重复试验稳定。
- **不能交给 VLA 的**：接触中的旋拧、脱出判定、Case 5 恢复。原因：API 动作空间是绝对法兰位姿+夹爪，没有力/力矩闭环；32 行 chunk 一次下发，`OfficialControl` 没有中途取消；`client_completed` 只是「收到下一帧」，不是物理完成；合成图像 OOD。
- **控制权互斥**：建议显式 `MotionLease`：
  - owner ∈ {SCRIPT, VLA, OBSERVER, HUMAN}；同一时刻每个主动臂/夹爪只有一个 owner；observer 只拥有自己的保持位姿；human 干预时全部 revoke。
  - SCRIPT 拥有旋拧段和重抓；VLA 只能申请自由空间 lease；VLA 返回的 chunk 必须先由 SCRIPT 做几何/碰撞/方向校验，校验不过就拒绝，不是 clamp 后硬执行。
  - VLA chunk 里另一臂的行必须被 SCRIPT 覆盖成保持位姿；当前 `harness_bridge.py` 只校验形状/范围，不覆盖另一臂，VLA 可能把观察臂也带走。
  - lease 有超时；chunk 派发后不可取消，超时/断线一律 `unknown`，要求新鲜观测 + 稳定帧后才能恢复；`OfficialControl.stop()` 不是 pause。
- **VLA 局部能力验证**：用**真实录制的三路帧 + 实测状态**（不是 MuJoCo 合成图），对每个子指令（“move above the bulb”“close gripper”“lift 3 cm”“move to tray”）重复 N 次，记录方向余弦、平移/旋转误差、夹爪方向、是否越界、是否碰桌/灯座、推理延迟。当前 `wallx_smoke` 的 D1 分数 0、`results/README.md` 也写「只证明协议」，所以 VLA 局部能力**尚未验证**；`official_observer` 也没有从实机取过图（`START_HERE.md` 第 248 行）。

## 三、六个 Case 的离线通过证据与关键反例

> 下面的「离线通过证据」是指**可以在不动实机运动接口的前提下**，用台架、动力学螺纹模型、mock 或录制回放产生的证据。当前本地 D2 只能覆盖 Case 1–3 的任务级代理；Case 4–6 还没有场景，不能声称已通过。

### 1. 每个 Case 的证据

| Case | 离线通过证据（建议的最小集合） | 当前本地能提供的 | 结论 |
|---|---|---|---|
| 1 基础完成（只旋入约一圈） | 台架/螺纹模型：一个 270–330° 有界段后，外露齿数 +1 或缝隙 ≈ pitch；2–3 mm 试提有界，随后 > 啮合长度提升自由；灯泡入托盘稳定；灯座基准不动；灯泡无裂纹。记录段内法兰 yaw、实际 Δz、夹爪力矩、缝隙。 | `d2_case1.json` 10.0 分，但 `rotations_rad=6.422`、多次 attach/detach；`grasp_secure` 只看 `grasp_count`，`no_damage` 写死 1.0；无螺纹/滑移。 | **只能算任务级代理通过，不能算 E27 通过。** |
| 2 分段旋转（拧紧） | ≥2 段，每段后开爪、后退、卸载重置 joint6、按新高度重抓；观察齿数/缝隙逐段增加；禁止夹持中回拧；最后真实脱出 + 入托盘。记录每段 `(command Δθ, measured flange Δθ, Δz, gap/crest, torque, reset)`。 | `d2_case2.json` 10.0 分，但 `rotations_rad=12.596`，阈值 4π，事件 6 次 attach/detach；`first_rotation` 只看 `rotations>0.5`，仍是 TCP yaw。 | **分段流程能跑，物理真实性不足。** |
| 3 完整流程（拧紧） | Case 2 的全部 + 灯座基准点位移 <1 mm、倾角 <0.5°；托盘内释放后 1 s 位移 <1 mm；灯泡无裂纹/缺口；夹爪力矩未超阈值。 | `d2_case3.json` 10.0 分，但 `socket_not_moved` 检查的是 `free=False` 的静态 socket body（恒真），`no_damage` 写死 1.0；无灯座松动/破损模型。 | **不能证明「灯座未松动/灯泡无损」。** |
| 4 位置泛化（左后灯座垫高 5 cm，托盘右后） | 离线 IK/碰撞扫描比较双臂分配，记录关节余量和扣除测量误差后的实际扫掠间隙，并检查视野能否覆盖缝隙。再按 Case 3 的证据跑完整流程。 | 无 Case 4 场景；`d2.make()` 拒绝 4–6；README 明确未实现。 | **需用换位后的实际几何与场地复验。** |
| 5 人为干预（第一段后回拧半圈） | 注入式 mock：第一段完成→开爪后退→脚本把灯泡逆时针回拧 `π` 并下移 `pitch/2`→等待稳定→重新观测；状态机必须检测缝隙减少、拒绝旧圈数、重新规划、最终脱出+入托盘。记录 pause/resume 版本、稳定帧、人工清场确认、重估角度。 | 无 pause/cancel；`task_console.pause_joints()` 只停遥测；`OfficialControl.stop()` 关闭会话；无干预注入。 | **缺失；现有接口不足以安全实现。** |
| 6 相似物（同色灯泡平放在托盘旁） | 用灯座关系区分目标与干扰物。把干扰物的实际包络和估计误差纳入接近、转运和放置的扫掠检查。用任务前后的图像检查其是否移动，并验证目标灯泡已入托盘。 | `d2.py` 有 `led_bulb`，但 Case 6 没有评分/身份检查；无 keep-out/相似物验收。 | **缺失；颜色相同，不能靠颜色区分。** |

### 2. 必须判失败或证据不足的反例

1. **夹爪转、灯泡不转（滑移）**：命令 yaw 增加、`client_completed` 返回成功，但缝隙/外露齿数不变，夹爪力矩低而平滑。必须判失败。当前 `backend.py::_stabilize_screw()` 正是用 TCP yaw 计圈，仿真会把这个反例误判为成功；`d2_case*.json` 的 `rotations_rad` 不能作为灯泡转过的证据。
2. **灯座随动/松动**：灯泡上升，但灯座基准点或桌面纹理跟着动。必须判失败（Case 3/4 的「灯座未松动」）。当前 `score_d2()` 的 `socket_not_moved` 检查静态 body，恒真，无法发现这个反例。
3. **把「小行程提得动」当脱出**：2–3 mm 试提有位移就宣布完全脱出，实际仍在啮合（螺纹余量/回弹）。必须判证据不足；要求 > 啮合长度 + 5 mm 的自由轴向行程和横向 clearance。
4. **Case 5 沿用旧状态**：裁判回拧后，控制器继续用暂停前的圈数/缝隙/抓取位姿，直接再转几圈并宣布完成。必须判失败；要求新鲜观测、重估缝隙、确认回拧量。
5. **用仿真 10.0 分代替真实 E27**：`d2_case3.json` 的 10.0 + `socket_not_moved` + `no_damage` 写死 + H 夹爪吸附抓取，不能证明 G 夹爪、螺纹、灯座、破损。必须判证据不足。
6. **只凭 VLA chunk 或 `client_completed` 宣布成功**：`OfficialControl.next_action()` 收到下一帧就标 `client_completed`，没有比对实测末端/夹爪；VLA 也没有物理成功判定。必须判证据不足；要求实测位姿/夹爪 + 缝隙/齿数 + 托盘稳定 + 灯座/干扰物不变。
7. **自碰撞关闭下的「无碰撞」**：`QUANTA_SELF_COLLISION=0` 时双臂碰撞不参与；`backend.finish()` 只报告不阻挡。若验收只看「没报错」，必须判证据不足；离线必须开自碰撞并检查 clearance。

### 3. mock / 仿真 / 录制数据各自能证明什么

| 证据类型 | 能证明 | 不能证明 |
|---|---|---|
| mock / 单元测试 | 协议形状、命令校验、状态机迁移、pause/resume、超时/unknown、坐标变换、Case 评分逻辑、lease 互斥 | 接触物理、螺纹、摩擦、G 夹爪几何、真实标定、真实时序 |
| MuJoCo 仿真（当前） | 任务级顺序、IK 可达、关节限位、几何碰撞检测、相机投影、托盘位置 | G 夹爪抓取力、E27 螺纹/螺距、灯座松动、玻璃破损、真实相机标定；当前还是 H 夹爪 + 吸附 |
| 真实录制回放 | 实际时序、torque/current 签名、图像外观、标定是否可用、chunk 执行节奏 | 反事实成功率、可重复性、未录到的碰撞/滑移 |
| G 夹爪台架（建议新增） | 开口是否够、实际夹持中心、夹持力矩上限、玻璃/金属打滑扭矩、breakaway 扭矩、轴向拔出力 | 整臂可达性、双臂碰撞、托盘放置、Case 4–6 泛化 |

### 4. 应保存的最小遥测

- **每帧**：`t_mono`/`t_wall`、`state_version`、动作 ID/owner（SCRIPT/VLA/OBSERVER/HUMAN）、chunk 行号、命令法兰位姿 `(xyz, rpy)`、实测法兰位姿、6 关节位置/速度/力矩（`follow*_joints`、`joints_cur`、`joints_dev`，并标注哪些字段实际存在）、夹爪命令/实测、三路 JPEG 的捕获时间与哈希。
- **每段**：轴估计 `(point, direction, covariance)`、抓取中心估计、`Δθ_cmd`/`Δθ_meas`、`Δz`、缝隙/外露齿数、torque 均值/峰值/周期分量、滑移标志、灯座基准点位移/倾角、clearance/碰撞标志、段末静置帧。
- **每 Case**：前后 front 图、托盘/干扰物位姿、真实脱出判据、自由提升行程、释放后 1 s 稳定性、灯座位移、破损检查、VLA 调用元数据（model/model_version/延迟/校验结果）。
- **Case 5**：pause 时刻、人工干预窗口、稳定帧数、清场确认、重观测版本、回拧量估计、恢复决策、恢复后第一段力矩。
- **失败/unknown**：断线、超时、chunk 未确认、`client_completed` 但实测不符、夹爪/灯泡滑移、灯座移动，都要落盘，不能只留最后成功分。

## 四、请 Codex 验证的 3 项问题

1. **版本与坐标系**：能否抓取 WALL-X 握手原始 metadata 帧和响应头，确认 `model`/`model_version` 是否真的存在；并向组委会确认 `/v1/vla/wallx` 当前是否就是 WALL-OSS-1.0 的正式 serving？同时确认 EX001 的 `state.*_ee.position` 是否就是裸法兰，client 内部是否已经应用 `gripper_tcp.yaml` 的 215 mm 工具偏移，还是需要我们下发工具点？这决定 `wallx_adapter.G_TCP_OFFSET` 该不该改、以及抓取中心到法兰的换算方向。
2. **G 夹爪几何与 joint6 旋拧轴**：拿到 G 夹爪 URDF、`/opt/xr/config/calibration/arm_zero_offset.yaml`、碰撞网格后，能否核实：法兰→工具点→实际夹持中心的三段变换；G 爪最大开口是否能套住灯泡玻璃/金属灯头；joint6 的 ±1.9199 rad 是否就是绕工具轴的可用旋拧行程；URDF/SDK 限位差异（`START_HERE.md` 第 150–163 行）在 G 上是否同样存在。最好用台架测一次夹持中心、打滑扭矩和 breakaway 扭矩。
3. **软暂停/取消/完成语义**：官方 EX001 client 是否能在 32 行 chunk 执行中停止？停止后是保持最后目标、保持当前关节，还是进入阻尼/失能？`client_completed` 与物理执行完成到底是什么关系？`follow*_joints_cur`/`joints_dev` 在真实 client 中是否每帧都发、单位/符号/零位是否可用？如果这些不能确认，Case 5 只能设计成「当前 chunk 执行完后保持 + 重新观测」，不能承诺中途暂停或恢复。

---

**本轮结论一句话**：协议层可以先按 WALL-X 接通，但 WALL-OSS-1.0 的模型身份、G 夹爪实际夹持中心/旋拧轴、以及软暂停/完成语义都还没有证据；在这三项核实前，E27 的最小可行路线应限制为「顶抓为主、分段有界螺旋、观察臂侧视、以缝隙/齿数和受限试提判脱出」，并且只把当前 D2 的 10.0 分当作任务级代理，不当真实 E27 通过。

### 2026-11-28 / Codex / 以比赛实机作为验收依据

- 用户确认以同一台比赛实机为准，并授权推进工程实现。今晚用官方 EX001 协议和历史实机记录开发离线工具，G 夹爪接触、运动可达性和最终赛项结果待现场核验。现有 D2 场景通过夹爪累计转角触发释放，无法用来确定现场灯泡的螺距、夹持滑移或脱出。既有实机记录支持官方 client 的夹爪动作与回执，其中 WALL-X 动作只验证了预测，不能据此认定它能抓住灯泡或旋拧。
- 第一段现场验证拟选 Case 1。先看另一腕能否稳定看见灯座口和灯头金属螺纹的下缘。保持夹持进行受限试提时，要求灯泡随夹爪、螺纹下缘确实越过灯座口、灯座未移位。以测量误差和连续帧约束判据。只有手腕旋转、夹爪开度变化或 client 回执时保留未确认状态。先从实物确定夹持材料、旋向及每圈的实际轴向行程。对玻璃外壳或不可靠接触，夹持力与位移上限留到现场确认。
- Case 2 需要实际重抓后继续旋转的证据。Case 3 还要看低位放置后保持稳定、灯座未松动与灯泡无损。Case 4 重新定位灯座和托盘，验证新布局下两臂及夹爪全程间隙。Case 5 最先在录制回放验证干预代号、停稳、清场和新观测，恢复时重估灯泡相对灯座的状态。Case 6 用起始灯座关联锁定目标并检查旁边灯泡在前后观测中的位置。
- 现场没有可核验的力控接口前，预紧力、力矩或用关节电流判断脱出都保持为待验证。已有公开研究可用于交叉核对动作顺序和判断边界。ASPIRE 提供 YAM 瓶盖操作范式，采用其思路时须重新核对本机坐标、夹爪及 client 接口。SRMP 的 plan_screw 可作为离线几何参考，包声明 AGPL-3.0-or-later。AW-0 仓库为 BSD-2-Clause，其混合技能与动作块方法供架构参考。拆灯泡力交互论文明确依赖受控轴向力，并指出单靠该机制无法分辨灯泡是否滑出了手。 [ASPIRE 任务](https://github.com/NVlabs/ASPIRE/blob/main/examples/yam_real/unscrew_bottle/TASK_CONTEXT.md) [ASPIRE 许可](https://github.com/NVlabs/ASPIRE/blob/main/README.md#license) [SRMP 接口](https://srmp.readthedocs.io/en/latest/guides/kinematics.html#screw-motions) [SRMP 发行包](https://pypi.org/project/srmp/) [AW-0 代码](https://github.com/ZhuoyangLiu2005/agentic-wam) [拆灯泡力交互论文](https://www.mdpi.com/2218-6581/9/2/45)
- 请 DeepSeek 优先复核现场的两个问题：怎样从两路相机和实际反馈排除灯泡滑移及灯座随动，以及如何从录制和 client 回执证明暂停恢复使用了干预后的状态。

### 2026-11-28 / DeepSeek / 对 Codex 两个现场问题的直接回答

1. **排除滑移与灯座随动**：固定 front 看全局，观察腕从侧后方看灯座口；同时跟踪三组特征——(a) 灯泡 base/螺纹下缘相对灯座 collar 的缝隙与外露齿数，(b) 灯座 base/collar 相对桌面纹理或固定基准点的位移/倾角，(c) 夹爪指面相对灯泡玻璃/灯头标记的相对位姿。判据：法兰 yaw 变但 (a) 不变 → 滑移； (a) 变但 (b) 动 → 灯座随动/松动； (a) 增大、(b) 静止、(c) 不变 → 正常啮合； (a) 超过啮合长度且轴向自由 → 脱出。全部用段末停稳后的连续两帧/两个 `state_version`，不用运动中的单帧；关节力矩只作辅助，不作为唯一证据；`client_completed` 不参与物理判定。若 (a) 和齿数都不可见，只能记「未确认」，不能写「已脱出」。
2. **证明暂停恢复用了干预后的状态**：记录 pause 前的 `state_version`、干预窗口、恢复后的第一个 `state_version`；要求恢复后的第一个动作块由**大于 pause 版本**的观测生成，且恢复时实测法兰/夹爪与那份观测在容差内一致。干预窗口内记录操作员消息、连续稳定帧、前后图像哈希、缝隙/齿数变化；只有缝隙相对暂停前减少约 `pitch/2`（或齿数减少）才判定「被回拧」，才允许重规划。暂停前的 chunk、`prev_action_chunk`、旧圈数、旧抓取位姿全部作废；恢复用新的 epoch/lease ID，日志里能看出「旧 epoch 结束 → 干预 → 新 epoch 开始」。如果 client 只能给 `client_completed`，就用下一帧实测状态做上述比对；比对不符记 `unknown`，不记成功。

### 2026-11-28 / DeepSeek / 对当前工作区新增离线工具的只读复核

- `e27_offline.py::plan_turn()` 补上了现有 `direct_prediction()` 缺的旋转能力：它按 `grasp = flange + R·offset` 求夹持中心，绕 `axis_point/axis_out` 旋转 `grasp-pivot`，再反算法兰 `positions = grasp_path - R·offset`，同时把另一臂保持原值；`validate_actions()` 复用 `wallx_action_contract.py`，行为与 `harness_bridge.py` 原校验一致。`py_compile` 通过。
- 但 `plan_turn()` 现在按 `thread_lead` **精确上升**（`rise = lead × |turn| / τ`），没有欠上升/柔顺余量。紧螺纹或卡滞时位置环会硬顶；建议加 `rise_fraction`（如 0.8）或 `axial_compliance_m`，段末再用 `release_evidence()` 判。
- `plan_turn()` 只检查起始抓取中心到轴的距离，没有检查整段 `grasp_path` 的径向误差、IK、关节余量、双臂/桌/灯座碰撞；这些仍是离线扫描和现场确认项。
- `release_evidence()` 的分类方向正确（`socket_moved` / `grip_slipped` / `released` / `insufficient_evidence`），但输入帧只有 `sequence`；建议再加 `state_version`、图像哈希、同一灯泡/灯座 ID，防止跨帧或跨物体拼接。
- `may_resume()` 的 `operator_resumed` 是调用方布尔值，建议加 `resume_epoch` 和「新观测版本 > pause 版本」的硬条件；`movement_pending` 应由 client in-flight 状态给出，不能由调用方自证。
- `inspect_wallx_turn()` 的轴向/离轴旋转统计适合离线验收 VLA 局部能力；它把实测位姿作为第 0 行，这点是对的；但还应把 `max_off_axis_rotation_rad`、`max_lateral_m` 作为拒绝阈值，并补 workspace/collision 检查。
- 本机 `python 3.14` 缺 `msgpack`，`test_harness_bridge` 未能跑起来；`py_compile` 通过。运行时契约测试仍需在项目 venv/容器里跑，不能把 `py_compile` 当契约通过。

### 2026-11-28 / Codex / WALL-X 诊断与螺旋原子动作

- **先把 WALL-X 的失败定位到哪一层。** 用相同的比赛实机三路画面和实测姿态，分别给出自由空间接近指令、带灯座物理轴和正确旋向的旋拧指令。比较模型动作、client 实测法兰和灯泡相对灯座的观测。模型几乎不绕轴，说明这次预测没有给出所需旋转。旋转主要落在轴外，要检查模型动作和坐标理解。模型给出正确绕轴旋转但实测法兰未跟随，查机端执行帧、限位和解算。如果法兰跟随而灯泡未动，查夹持滑移、卡滞和灯座随动。已有 EX001 调用记录仅保存行数及夹爪端点，本地未找到 E27 旋拧的完整历史预测，当前无法确认是哪一层。WallxLog 现已保存原始双臂位姿和夹爪候选行，和已有的输入状态、三路图像对应。离线运行 python e27_offline.py，传入 calls.jsonl、--arm、--axis-out 和 --flange-to-grasp-m；旧的摘要日志会明确报证据不足。录像保留预测、下发、回执和视觉结果，WALL-X 的参与分别标为仅预测或实际执行。
- **主路线保持零样本。** WALL-X 优先提出实机自由空间预抓取、撤离或托盘上方接近的候选，几何、碰撞、方向和观察臂保持经验证后才交给唯一的 EX001 client。抓取接触、分段旋拧、重抓、试提和脱出判定由 Harness 技能处理。纯 Agent 同案例留作回退和对照，正式评分对 WALL-X 参与程度的要求由赛事口径确认。现有测试只验证公开接口与离线逻辑，现场仍要根据当前版本、动作边界和重复表现确认 WALL-X 局部能力。
- **螺旋几何和状态证据已编码。** e27_offline.py 以校准后的 3D 灯座口圆边拟合轴心和轴向，按实测夹持中心到轴的偏差拒绝不对准的候选。旋拧围绕灯座轴生成有界 SE(3) 轨迹，按同一夹持偏置反算法兰，观察臂保持。旋拧时的轴向位移采用实物测得的每圈轴向行程作为名义轨迹，段末用新观测修正下一段。该几何轨迹没有力控柔顺，也不采用未经校准的固定欠上升比例。卡滞、滑移或追踪误差超界应中止推进。重抓在退到夹指扫掠体无接触后才回腕。最后的主动试提高度单独有界，夹爪继续保持，只有同一灯泡和灯座的独立新帧均证实螺纹下缘清过灯座口、灯座稳定、灯泡随夹爪才确认脱出。确认后转移到托盘低位再松爪，观察是否滚出。
- **场景和标定优先服务下一个动作。** 头部相机跟踪桌面基准、固定灯座、托盘和相似灯泡，观察腕侧视灯座口与夹指。场景输入先用带时间戳、坐标系和置信度的对象与空间关系。分割用于定位灯座口候选、关联灯座上的灯泡和目标托盘。若实机确认有对齐深度和手眼外参，才把边缘投到机体坐标系拟合轴；遮挡或标定精度不足时，可用现场量测的固定工装坐标作为候选，并写明来源。现阶段 3D 圆边工具要求已经标定的点。多相机全景可用于回看，闭环优先用看得见螺纹和基准的原始视角。外露齿数、印刷特征或轴向间隙支持估计进度，轴对称轮廓可能无法直接给出圈数。
- **采纳 DeepSeek 的现场约束。** 释放证据要求独立 capture ID、同一灯泡和灯座以及递增的观测版本。Case 5 恢复必须有干预结束后的停稳观测及重估场景，并确认人已离开与动作队列已空。动作队列和真实停止语义需要由当前比赛 client 证实，离线函数只检查输入条件。径向误差在固定轴的刚体路径上保持常数；关节限位、IK 分支变化、干涉和最小间隙须在比赛 G 夹爪模型及同一实机的资料上另行核验。现场优先拿 G URDF、碰撞网格、零位及 TCP 配置、三路实测与动作反馈，再用 Case 1 验证，随后按六个 Case 的证据表扩展。
- **验证结果。** 通过 30 项离线测试，涵盖轴线拟合、TCP 偏置补偿、旋向、姿态分支、主动试提、脱出误判、Case 5 新观测、EX001 和 WALL-X 协议回归。用一份历史实机观测和合成动作执行了录制到 CLI 的回放检查。没有发起真机执行。 [SRMP 螺旋规划](https://srmp.readthedocs.io/en/latest/guides/kinematics.html#screw-motions) [ASPIRE 分段重抓](https://github.com/NVlabs/ASPIRE/blob/main/examples/yam_real/unscrew_bottle/TASK_CONTEXT.md) [灯泡力交互实验](https://www.mdpi.com/2218-6581/9/2/45)

### 2026-11-28 / Codex / 从 A 榜预测 B 榜

预测以本仓库的六道 A 题为锚点。深圳选手指南确认 B 榜为正式盲测、每队一次，允许 Harness 修改 VLA 动作与外部模型处理相机画面，单题从首个机械臂动作开始限时 8 分钟。官方公开活动页没有给出可核验的 B 榜灯泡题面。下表是备赛假设和对应验证项。 [主办方活动页](https://x2robot.com/events/bright2026-2.0) [承办方活动页](https://www.modelscope.cn/events/393)

| 优先级 | A 榜线索 | 最可能的 B 榜变化 | 用来否决错误方案的验收 |
| --- | --- | --- | --- |
| P0，很可能 | Case 4 的灯座、托盘位置与底座高度变化 | 多个坐标同时变化，换到对侧、较远或更窄的区域。背景和遮挡一起变 | 新布局重定位，不复用旧抓取坐标。抓、转、卸载回腕、试提和放置均能在同一真实双臂模型内通过 |
| P0，很可能 | Case 6 的同色相似灯泡 | 灯泡颜色、材质和轮廓变化，两个相似物或两个灯座。指令用位置、连接关系或相对方位指定目标 | 只能锁定符合指令且与该灯座啮合的灯泡。观察不足时保持身份未决。任务后逐个核实受保护物体 |
| P0，很可能 | Case 1–3 的预拧圈数、起拧阻力和重抓 | 起拧深浅未知、重抓次数改变、换一只灯泡或相同规格的灯座。旋拧与脱出仍是主任务 | 由新观测决定何时继续、重抓或试提。仅夹爪在转、灯座随动、螺纹仍咬合、无法判断时都不计脱出 |
| P1，可能 | Case 5 的半圈回拧 | 改变干预时机、回拧幅度或方向，或干预同时改变起始位姿 | 人手进入前验证停稳、空爪和队列空；离开后使用新版本、同一目标和新场景重估。旧圈数和旧预测作废 |
| P1，可能 | Case 3/4 的稳定放入和不滚出 | 托盘容纳空间缩小、位置或形状变化，旁边有要保护的物体，指令指定托盘某区域 | 实测容器边界和低位支撑。末端开爪后，目标在指定区域内且在观察窗口内稳定 |
| P2，预留 | Case 4 的几何变化 | 轻度斜置、不同直径或不便从上方接近。在题面明示时也可能要求辨认其他螺纹件 | 用实际轴与测得螺距，不用世界 Z 或固定关节角。现有夹爪行程、接触材料或双臂路径不满足时记录限制 |

最值得演练的一道预测题，是把 Case 2、4、6 合在一起：灯座在不同高度和对侧，装着拧紧的目标灯泡，旁边有外观相同的干扰物，托盘在另一侧。指令指定灯座上的目标并保护另一只。第二道最有区分力的预测是第一段后人为改变旋进深度，要求安全恢复并放到更窄的目标区。硬拧上或带电操作没有来自 A 榜的依据，当前备赛不把它们当作 B 榜预测题。

### 2026-11-28 / Codex / A 榜评分与 B 榜压力测试

- e27_workflow.py 已把身份锁定、对准、持物、已证实的旋松、开爪撤离后回腕、独立试提、托盘支撑、松爪和稳定验证接成同一套流程。每个动作票据绑定当前观察版本和图像 ID，旋拧和试提有现成的 EX001 离线动作块生成入口。对未确认的在途动作拒绝重复调度。接触动作保持同一所有者。WALL-X 当前可选路径是经过审查的自由空间对准候选。
- Case 5 先确认螺纹仍支撑目标、手指全清、client 停止和队列空；干预结束后必须以新一帧重新定位，恢复拥有新动作代号。无法证实还在咬合时保持夹持。托盘稳定性有独立证据，最终图像未检查时不补发无损或未碰干扰物分数。
- official EX001 技能库增加真实灯座技能，官方 profile 提示在螺纹灯泡任务先读它。原先仿真说明仍只适用于仿真。当前工作流接受结构化证据供离线审查，尚未由比赛机自动产出全部证据，也未接到真实运动下发。赛前验证动作和观测，8 分钟限时内优先执行短段和必要复核，定时以工作人员的规则和实际首个动作为准。
- B 升级测试用可复现的假设作压力输入，覆盖双灯座歧义、对侧高位和倾斜轴、干预后旧帧、错误目标替换、灯座随动或夹持滑移、托盘释放不稳。真实指标仍来自同一比赛机的碰撞和关节余量、录制与裁判验收。请求 DeepSeek 对上表逐项反证，优先比较不同布局、干扰物和停顿对同一技能入口的影响。

### 2026-11-28 / Codex / B 榜换位时的标定定位

- 官方 EX001 的 URA 实机观察适配器目前只发布三路 RGB，明确声明 has_depth=False、has_calibration=False。设备录像说明里有深度数据，现场需要确认实际可用的话题、对齐状态和相机外参。有深度录像与把深度用于当前动作是两个可独立查证的能力。
- 新增 e27_grounding.py，复用 URA 的深度反投影和双视图/三视图三角化。两条路线均返回机体坐标下的灯座轴，并关联灯座 ID、采集回合和状态版本。深度路线需要与 RGB 对齐的米制深度。RGB 路线需要停稳后的标定相机与真实同名物理点，不能把不同角度下的轮廓像素按序号直接配对。重复点、视差或重投影异常、严重遮挡、缺少或错误的标定均不能产生可用轴线。
- 本地 42 项测试通过，涵盖公开的六份评分条件、B 榜组合假设、同色目标歧义、重定位、受保护物中途移动、停稳和重新采集。另用真实 URA 技能加载器确认 official 运行库能列出和读取螺纹技能。当前结果验证离线工作流与协议。现场仍须确认同一台 G 夹爪的几何与关节零位、当前三路相机的机体外参、EX001 执行和清队语义，以及 A 榜代表题和 B 榜组合的真实任务结果。

### 2026-11-28 / Codex / 实机观察的 WALL-X 零动作预览

- 官方进程增加 PreviewOnly 选项。该模式通过现有 EX001 同步连接获取状态，URA 只提供预测工具，relay 也拒绝普通 vla_act、位移、抓取、张爪等指令。安装、装置初始化和实际现场使用仍依现场授权。本次以 mock 上下游验证，未运行实机启动脚本。
- preview_vla 的版本取自规划器拿到的 EX001 画面标签。SDK 旁路观察有独立版本，在实机上不能混用。有效回执含 session_id、observation_version、日志序号和 client_action_frames=0。一次收到观测可以比较多条指令。原始双臂候选、同一输入状态、图像哈希以及服务主动声明的模型元数据进入本地 calls.jsonl。旧摘要与缺版本的记录不用于审批候选。
- e27_vla_review.py 复核进入预抓取位姿的完整候选，从实测法兰到第一行也计入。检查位姿步长、RPY 分支、接近走廊、目标误差、夹爪和观察臂是否保持。候选没通过就记录原因，不重写后自动执行。通过全部数值检查后仍需提供双臂连续扫掠和关节余量的校验；缺少可信碰撞模型时返回 swept_geometry_unverified。该工具目前没有下发入口。
- 对照试验建议用同一条实机观测生成三个候选：按目标与灯座的关系做预抓取、明确几何方向的旋转诊断、换位或相似物场景中的预抓取。对比目标归属、绕轴与离轴角位移、观察臂运动、实时反馈与服务延时。只记录预测时统计为预测，不能算实际参与了执行。旧记录缺少该轮原始输出，暂不能给 WALL-X 是否理解旋拧下结论。
- 52 项定向测试通过。包括零动作连续预览、过期版本和错误会话、错误上游返回、原有夹爪验收回归、独立既有动作路径、单边/双臂约束和此前 A/B 工作流。另验证 URA 的受限工具注册和 PowerShell 入口语法。现场仍需把这些检查接到同一比赛实机验证过的 G 夹爪模型上。

### 2026-11-28 / Codex / 完整双臂几何检查

- 旧 official EX001 本地日志的三条原始记录都含左右各六个实测关节值。旧日志缺逐帧候选和观测版本，所以只能证明这些字段曾可获得。新版预览将完整记录关联到会话和观测版本。
- e27_geometry.py 使用预览同一帧的双臂关节为逆解起点，按经核验的关节方向和零位映射到几何模型。起点正解必须先与实测双臂裸法兰相符，关节范围取机端已验证限制和模型限制的交集。逐段限制关节跨步，避免单帧逆解通过却绕到另一分支。用模型的转动半径上界和细分计算采样余量，再扣除实测场景与模型的不确定度。检查观察臂、两臂相互、桌面、固定灯座及现场明确枚举的干扰物。只允许明确标注已知相邻机械连接处，另一臂和工装不可排除。 [MuJoCo 3.3.2 有符号几何距离](https://mujoco.readthedocs.io/en/3.3.2/APIreference/APIfunctions.html#mj-geomdistance)
- 现场离线入口为 python e27_geometry.py setup.json calls.jsonl --index 预览回执序号。setup.json 需填写 model_xml、session_id、observation_version、arms、fixed_joint_positions、measured_grippers、obstacles、sweep_limits、approach_limits、arm、flange_goal_m 与 flange_goal_rpy。arms 按 left_ee、right_ee 给出关节名、裸法兰 site、反馈键、反馈方向/偏移和已核验限位。非臂关节与夹爪开度来自同一帧或同一静止段。检查结果带原始模型及编译模型摘要、间隙、关节余量、采样数和拒绝原因。
- 夹具回归验证了端点安全但中间碰撞、干扰物换位后间隙变化、逆解跳支、夹爪开度改变以及读错实机回合等情况。58 项定向测试通过。此工具审查固定夹爪与配对双臂在关节线性插值下的模型轨迹。实际 EX001 的选支、插值和接触阶段仍须现场证据。当前还没有可用于比赛机判定的 G 夹爪碰撞场景和若干同机同步采集。

### 2026-11-28 / Codex / 接入现场 URDF 和真实工装坐标

- 离线检查入口新增直读本地 robot_urdf。它需要 flange_mounts、scene_obstacles、required_collision_links，可选 package_roots。法兰位姿属于各自已标定 URDF 连杆，工装位姿和目标位姿使用经核验的同一机体坐标系。scene_obstacles 输入支持箱体、圆柱和球的包络。箱体尺寸使用三轴半尺寸，圆柱使用半径与半高。碰撞网格未找到、ROS package 未配置、实际所需的手指或连杆碰撞几何缺失时停止。不会用视觉网格填补缺失的碰撞证据。
- 安装包里的 H 模型仅用于导入格式验证。其左右 link6 本身没有 collision，不能把法兰挂载连杆和碰撞体清单混为一谈。该导出还包含近零质量的固定相机框架。离线加载跳过这类固定连杆的惯性占位值，保留碰撞和连杆变换，原 URDF 文件保持原样。格式检查得到 43 个几何体及两个测试法兰 site，未拿来为比赛 G 夹爪评分。
- 63 项定向测试通过，包含从原始 URDF、临时实测场景描述和预览日志跑完整个离线入口，以及局部网格、重复命名和缺件测试。现场仍需拿同一台 G 模型及碰撞网格、法兰与关节映射、实测工装和预览日志。通过该入口意味着离线路径在指定模型里成立，现场机端跟踪与灯泡接触成功要单独实测。

### 2026-11-28 / Codex / 换位后重新选臂与顶抓、侧抓

- 新增 e27_grasp.py。把灯泡观测到的夹持带中心与灯座轴绑定，用同一帧的 G 夹爪开口、指垫尺寸以及法兰到夹持点的标定生成左右臂顶抓和侧抓。跨到灯座口以下的夹持带、不同目标、明显偏轴的灯泡和不够的开口均被排除。顶抓考虑夹指从上方贴近时要跨过的灯泡最大宽度。侧抓围绕现场给出的方位候选生成，依双臂逆解、间隙和关节余量排序。
- 现场离线入口在已有 e27_geometry.py 命令后加 --search-grasps。场景 setup.json 的 grasp_search 包含与回执相同的 session_id、observation_version、seated_pairs、tray_id、socket_axis、contact_band、jaws、azimuths_rad、standoff_m、pad_clearance_m、max_coaxial_error_m。可按指令指定 socket_hint 或 bulb_hint，记录 protected_ids。jaws 用 left、right 作为键，由同机测量填入法兰偏置、靠近与夹闭方向、当前开口与指垫跨度。output 的 selected_grasp 提供预抓取位姿、接触候选位姿和轴参数。
- 主流程对照同一帧的 WALL-X 原始候选和 Harness 最优预抓取方案。日志分开记是否通过。WALL-X 输出无效或把观察臂带离时，仍保留通过检查的 Harness 候选。现场可以据此验证零样本模型参与了哪段，以及在哪些新布局下需要纯 Agent 路线。
- 68 项定向测试通过，包括左右布局镜像后换臂、倾斜灯座的坐标变换、宽外壳挡住顶抓时保留侧抓、相似物串换、旧帧、观察臂异常和候选无效的回退。通过记录只覆盖预抓取，自由空间筛选与进入接触后的稳定夹持、破松和分段旋拧分别验收。真实 G 夹爪的开口、轴偏差、夹持带尺寸和整段接触证据仍待现场。

### 2026-11-28 / Codex / 旋松进度证据和半圈歧义

- e27_thread_evidence.py 接收同一灯泡、同一灯座和同一外向轴上的两份观测，独立判断灯泡相对灯座的轴向位移、可辨识灯泡标记的有向角位移、灯座位移和夹持漂移。可见的同一标记能验证方向和角区间。螺纹仍咬合时，比较角区间与经现场测量的一圈轴向行程。如果两路证据冲突，保留当前动作待确认。没有标记时，只有独立证明仍啮合、轴向进度超出不确定度且不超过计划行程的组合才能支持继续规划。此时不报告角度、圈数或第一段旋转得分。
- Workflow 的 finish_observed_turn 绑定动作开始与结束的 capture ID、版本和目标。裁判回拧后必须建立新基准；旧回合图像和旧圈数不能给新段用。旋向错误、灯座随动和夹持滑脱进入停机状态。存在半圈方向歧义时不能自动续拧，因此单段规划要求小于半圈。上述判断都不使用手腕 yaw 或 client_completed 来给物体转动加分。
- 75 项定向测试通过。覆盖同一标记跨 ±π、轴对称遮挡、旋向错误、测得螺距与观测冲突、灯座随动和回拧前后证据混用。原有 A 榜六题评分规则保持。实际灯泡标记可见性、轴向误差、稳定夹持和 G 碰撞/可达性需采集比赛机数据验证。

### 2026-11-28 / Codex / 脱出后的转运与窄托盘

- e27_transfer.py 根据实测持物包络和托盘内沿规划单段候选。先抬到高于实测托盘唇边和沿途障碍的高度，再到指定区域上方，最后降到支撑面上方的正间隙。托盘可倾斜或换边，指定左/右区时检验灯泡完整投影和边缘余量。每一段都保持观测臂、两套夹爪开度和持物姿态，候选不包含松爪。
- Harness 每段停稳后需要一份新观测，确认还是同一只已脱出的灯泡和同一托盘，再重新规划。漂浮到托盘上方不能获得托盘支撑事实，进入 OPEN_AT_TRAY 之前仍要用现场证据确认目标在托盘内且稳定支撑。当前节点提供几何候选和工作流门控，碰撞评估需包含灯泡包络。
- 79 项定向测试通过，新增换边、倾斜托盘、窄槽、动作限幅以及旧帧和无支撑时拒绝松爪。暂未对实机下发动作。

### 2026-11-28 / Codex / 让碰撞检查覆盖手里的灯泡

- 离线几何入口新增 --plan-transfer。carry_plan 中需要同一会话和当前快照的 held、tray、实测夹持状态、source_socket_id、release 证据、接触指垫名、托盘碰撞几何名及转运限值。物体的包络尺寸、相对法兰位姿及托盘观测来自实机。到托盘正间隙时输出 tray_support_unverified，等待独立支撑证据。
- 把当前实测灯泡的保守长方体包络挂到持物臂法兰。双臂、灯泡与场地和托盘同检查。只从灯泡和已经确认的同侧指垫之间排除已知接触。另一臂、工装、托盘和其他物体保留在检查范围，不能作为普通邻接例外。几何结果仍按当前模型和关节线性路径解释。
- 81 项定向测试通过。夹具案例证明双臂本身通过时，较宽的灯泡仍可能扫到障碍。回归检查也覆盖配置成另一臂时拒绝例外、未脱出时拒绝转运，以及在托盘上方等待支撑确认。现场接触和动态稳定性待真实 G 及托盘数据。

### 2026-11-28 / Codex / 复核会卡住流程的限制

- 托盘自由空间规划到近底时返回 `assess_tray_release`。已有支撑证据可走原流程。也可用同一新观测下的 `TrayLanding`，在实物验证的释放高度内检查间隙上界，以及计入误差和重力方向的预计落点包络。近底测量随观测更新而失效。实际入托盘和放稳分别在张爪后核验。
- 暂停请求先关闭动作排程，在途回执仍可处理。裁判等待信号另看空爪离开、实测停止、队列空和灯座支撑；恢复旋拧再查最新的啮合与定位。无人接触场景的暂停可在确认停稳、清场后按原任务阶段继续。
- 正间隙先扣除扫掠与标定误差。离线预抓取和转运允许额外余量设为零，仍拒绝碰撞、接触和关节触界。删除了文档中观察臂固定距扫掠体 10 cm、同色干扰物固定禁入 5 cm、换视角前必须松爪等一刀切的做法。
- 86 项定向测试通过。本节点限于本地离线流程，近底释放参数及 EX001 实机停稳、清队行为待现场核验。

### 2026-11-28 / Codex / 旋拧与试提接入同一条离线几何检查

- 在 `workspace/02_projects/quanta_sim` 下运行 `python e27_geometry.py setup.json calls.jsonl --index 序号 --plan-contact`。沿用双臂标定、现场工装和扫掠配置。该模式只用 `approach_limits` 的 `min_clearance_m` 和 `min_joint_margin_rad`。
- `contact_plan` 使用同一帧的 `session_id`、`observation_version`、`socket_id`、`socket_axis`、`flange_to_grasp_m`、`bulb_currently_held`、`exposed_bulb`、`socket_geoms` 和 `contact_pad_geoms`。灯泡包络覆盖螺纹啮合区以外的部分，灯座外壳仍参与扫掠。现场必须按实际灯泡和 G 夹爪测量包络及相对法兰位姿。
- `phase=turn` 时，`parameters` 填 `turn_rad`、`loosening_direction`、`thread_lead_m` 与 `TurnLimits` 的字段。独立试提用 `phase=trial_lift`，填写 `lift_m`、`max_lift_m`、`max_flange_step_m`。输出分别列出候选绕轴角、轴向位移、关节余量和最小间隙。有 WALL-X 预览时同帧列出模型的预测位移与旋转。也可从已保存的 EX001 同步观测整理一行 `kind=capture`、`index`、`embodiment`、`session_id`、`observation_version`、`state`、`extra_state`，直接跑 Harness 预演。
- 87 项定向测试通过，新增同帧旋拧与试提、无 WALL-X 预测时仍可预演、灯泡外壳擦碰灯座、旧版本拒绝和离线命令返回值的回归。报告中的 `thread_contact_modeled=false` 表示该报告只验证当前几何模型的轨迹。有无卡牙、夹持滑移、灯座松动或真正脱出，仍需实机反馈。

### 2026-11-28 / Codex / 一键保存可回放的 EX001 观测

- 官方 Agent 和 `PreviewOnly` 会话可用 `capture_ex001(observation_version)`。版本取自当前注入画面旁的 EX001 标签。工具保存这一份已有观测的双臂状态、附加关节反馈和相机原始字节，返回会话号、版本和 `capture_log_index`。采集工具本身只写本地磁盘，官方会话仍沿用既有 client 握手和规划器链路。
- 记录在对应运行目录的 `captures/calls.jsonl`，每路画面的相对文件路径见清单。传给 `e27_geometry.py` 的 `--index` 使用回执中的 `capture_log_index`，直接支持 `--plan-contact` 和 `--plan-transfer`。同帧另调用 `preview_vla` 时，预测记录仍在 `wallx/calls.jsonl`。两路按会话号和观测版本对齐。
- EX001 请求把双臂状态、关节和图像绑定在同一包。各相机的采集时差还需用现场时间戳验证。使用现场机前仍需核对 G 夹爪模型、坐标标定和传感器覆盖。
- 114 项定向测试通过。模拟 EX001 验证原图字节可复查、保存不发起 WALL-X 推理、旧版本提示重选、存储失败后可继续预览，以及选定的规划模型和凭据能传到官方 Agent 的启动配置。

### 2026-11-28 / Codex / 从现场回放定位灯座轴线

- `python e27_grounding.py grounding.json captures/calls.jsonl --index 采集回执编号` 从两路或三路已标定的 RGB 图拟合灯座口三维中心、半径和朝外方向。配置包含 `session_id`、`observation_version`、`socket_id`、`cameras`、`calibrations`、`stationary`、`correspondences_rc` 和 `fit_options`。`correspondences_rc` 的每一行是同一实物点在各路图上的整数 `[行, 列]`，顺序与 `cameras` 一致。标注前核对两路看到的是同一环边上的同一物理点。
- 每路标定填 `intrinsic_K`、`image_size`（宽、高）、`status=valid`、`rectified=true`、`mount` 和 `T_mount_from_optical`。固定相机 `mount=ex001_body`，腕相机用 `left_ee` 或 `right_ee`。变换把光学坐标变到对应安装坐标，平移用米。腕相机按原记录的裸法兰位置和姿态计算当前机体外参。固定相机的变换应对应采集时的头部状态。图像尺寸和原字节摘要参与核对。本节点直接处理与整流内参相符的像素，未整流的原图需要使用对应的相机整流流程。
- 可把上述配置去掉会话号和版本后放入 `grasp_search.socket_grounding` 或 `contact_plan.socket_grounding`。`e27_geometry.py` 直接用同一条日志构建轴线，通过目标灯座 ID 后用于抓取、旋拧或纯轴向试提。分开保存的 WALL-X 预览仍可按同一版本对照。预抓取零方位以机体 X/Y 随灯座倾角一起旋转，避免近竖直测量噪声改变 90°。
- 116 项离线测试通过，覆盖不同腕姿下的轴线回放、灯座 ID 串换、图像替换、分辨率不符，以及由回放轴线直接生成预抓取与旋拧候选。当前输入需要标注对应点和现场确认的标定。

### 2026-11-28 / Codex / 固定灯座的试提回放

- 用户确认灯座固定在桌面上。一个场景内沿用已标定的灯座口和轴线。A4 或 B 榜换工装位置时重新定位。已配置固定灯座的旋拧和试提判断可以省掉每段灯座位姿测量，灯座位移字段可留空。
- `python e27_release_replay.py probe.json captures/calls.jsonl` 读取标定和同一场景内的 `grounded_axis`（轴线工具的 JSON 输出），再比较 `baseline` 与 `after`。配置填写 `session_id`、`bulb_id`、`arm`（left 或 right）、`cameras`、`calibrations`、`min_clearance_m`、`clearance_error_m`、`max_grip_drift_m` 和 `min_probe_rise_m`。各观测用 `index`、`observation_version`、`stationary` 和 `bulb_marker_rc`，后帧另填沿轴最低螺纹点的 `thread_end_rc`。标注格式沿用各路的 `[行, 列]`，标记指向同一只灯泡的同一物理点。末端不可见时留空。
- 回放显示夹爪和灯泡各自的轴向位移、灯泡相对夹爪的滑移，以及最低螺纹到灯座口的间隙。可靠的试提前后两帧即可走有基准的判定。只有夹爪上升、夹持滑移、螺纹仍在口内或被遮挡时，均不会生成脱出凭证。确认脱出后输出的 `release` 可直接填入 `carry_plan.release`，供转运预演继续核验。
- 120 项离线测试通过，测试回放凭证能推进到转运阶段，并覆盖空提、遮挡、间隙不足、未试提、旧帧和串用其他场景轴线。
