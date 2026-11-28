# E27 拧灯泡任务流程与实现

适用场景为量子一号 Pro 双臂、G 夹爪、固定在桌面上的断电 E27 灯座，以及指定的杏色托盘或软垫圈。每轮先锁定灯座上的目标灯泡，再根据新观测完成旋下、脱出确认和放置。灯座在单轮内采用已标定的固定轴线，换工装位置或高度后重新定位。

**当前实现边界。** 官方 EX001 通道已实现采集、WALL-X 预览和通用位移、夹爪命令。E27 专用轨迹、几何审查、证据判定与评分已实现为离线工具和回放状态机。专用轨迹还未接入实机执行通道，比赛机 G 夹爪模型、相机标定及端到端真机结果仍待核验。

代码基线为 `0a20408`。120 项定向离线测试通过，覆盖六道 A 榜的状态机评分、预览和采集、轴线定位、扫掠检查、试提和转运。

## 总流程

```mermaid
flowchart TD
    O1["URA 读取任务与 EX001 观测"] --> O2{"锁定灯座、灯泡和托盘？"}
    O2 -->|歧义或遮挡| O3["补观测或澄清目标"]
    O3 --> O2
    O2 -->|目标唯一| O4["定位灯座轴线、夹持带和场地"]
    O4 --> O5["选左右臂、顶抓或侧抓；审核候选"]
    O5 --> O6["接近、对准、夹紧并复核抓稳"]
    O6 --> O7["绕轴有界旋拧一段"]
    O7 --> O8{"灯泡转动、啮合和关节余量如何？"}
    O8 -->|有余量且仍咬合| O7
    O8 -->|需重抓且仍受支撑| O9["松爪并离开灯泡"]
    O9 --> O10{"裁判要求干预？"}
    O10 -->|是| O11["暂停新动作；清场后重新观测"]
    O11 --> O19["空载复位腕部"]
    O10 -->|否| O19
    O19 --> O5
    O8 -->|可能已脱出| O12["保持夹持，独立轴向试提"]
    O12 --> O13{"灯泡跟走，最低螺纹越过灯座口？"}
    O13 -->|仍咬合且停稳| O7
    O13 -->|通过| O14["抬高、转运、降至托盘附近"]
    O14 --> O15["确认托盘支撑或已验证的近底释放间隙"]
    O15 --> O16["松爪并退开；复核入盘、放稳、无损"]
    O16 --> O17["归档证据，按 A 榜对应规则计分"]
    O8 -->|滑移、旋向错或动作结果未知| O18["保持已知状态；复核或结束该回合"]
    O13 -->|遮挡、空提或滑移| O18
```

## 1. 观测、目标锁定与坐标标定

```mermaid
flowchart TD
    P1["EX001 收到同一请求包内的三路 RGB、双臂法兰和关节反馈"] --> P2["绑定 session_id 与 observation_version"]
    P2 --> P3["capture_ex001 保存图像、状态与清单"]
    P3 --> P4{"指令和场景能唯一指向某个灯座上的灯泡？"}
    P4 -->|不能| P5["换视角或澄清；维持已锁定的保护对象"]
    P5 --> P4
    P4 -->|能| P6["建立目标 ID 与灯座、托盘和干扰物关系"]
    P6 --> P7["取灯座口同名点、相机内参与安装变换"]
    P7 --> P8["腕相机外参按当帧裸法兰位姿计算"]
    P8 --> P9{"标定、图像和三角化结果有效？"}
    P9 -->|失败| P5
    P9 -->|通过| P10["输出机体坐标中灯座口中心、方向、半径"]
    P10 --> P11["补齐实测灯泡夹持带、托盘内沿、工装和相似物包络"]
```

| 环节 | 现有实现 | 现场输入与输出 |
| --- | --- | --- |
| 采集 | [`OfficialTools.capture_ex001`](workspace/02_projects/quanta_sim/ura_integration/official_tools.py) → [`control_server`](workspace/02_projects/quanta_sim/official_control.py) → [`WallxLog.record_capture`](workspace/02_projects/quanta_sim/harness_bridge.py) | 用画面旁的 EX001 版本保存 `captures/calls.jsonl` 和原图。录制请求只写本地文件。同一请求包仍可能有相机采样时差。 |
| 锁定对象 | [`select_target`](workspace/02_projects/quanta_sim/e27_workflow.py) 根据已观测的 `seated_pairs`、指令中的灯座或灯泡提示，锁定 `bulb_id/socket_id/tray_id/protected_ids` | 区分灯座上的灯泡与托盘旁的相似物。语义识别、对应点和物体包络目前仍需现场测量、标注或由调用方提供，尚无自动生成整套 E27 场景标注的入口。 |
| 灯座轴线 | [`e27_grounding.py`](workspace/02_projects/quanta_sim/e27_grounding.py) 检查帧版本、图像摘要和分辨率，组合手眼变换，用已整流的两到三路 RGB 同名点三角化，再拟合圆口 | RGB 同名点指同一个物理点。也有独立的对齐深度投影函数，官方 EX001 观测适配器目前提供 RGB，深度和相机标定需另行确认。 |
| 几何场景 | [`compile_urdf_scene`](workspace/02_projects/quanta_sim/e27_urdf.py) 导入 URDF 碰撞网格、真实法兰和实测工装 | 同一比赛机器的 G 夹爪 URDF、关节零位、裸法兰到实际夹持中心的偏置、相机安装变换和桌面位置。托盘换位时同步更新目标区域和碰撞体。 |

## 2. 两臂分工、预抓取与控制入口

```mermaid
flowchart TD
    G1["灯座轴线、夹持带、G 指垫尺寸及当帧两臂关节"] --> G2["Harness 枚举左臂或右臂、顶抓或侧抓"]
    G1 --> G3["可选 WALL-X 同帧预抓取预测"]
    G2 --> G4["检查开口、夹持带深度、TCP 偏置和 EX001 动作格式"]
    G3 --> G5["检查预测首步、目标误差、另一臂与夹爪保持"]
    G4 --> G6["按实测关节起点做连续逆解与双臂扫掠"]
    G5 --> G6
    G6 --> G7{"审核通过？"}
    G7 -->|WALL-X 未通过| G8["采用已通过审核的 Harness 候选"]
    G7 -->|两路均不通过| G9["复查轴线、视角、腕部或场地后重算"]
    G7 -->|通过| G10["留下候选、版本、最小间隙和关节余量"]
    G8 --> G10
    G10 --> G11["任务要求：接近对准，闭爪后复核同一灯泡"]
```

| 环节 | 现有实现 | 通过条件与边界 |
| --- | --- | --- |
| 选抓法 | [`generate_pregrasps` / `rank_pregrasps`](workspace/02_projects/quanta_sim/e27_grasp.py) 用灯泡夹持带、G 夹爪开口和指垫跨度生成候选。根据扫掠间隙和关节余量比较两臂 | 顶抓需要跨过外壳，侧抓需要可达方位和周边空间。抓取中心与裸法兰之间用实际标定偏置转换。 |
| WALL-X 参与 | [`preview_vla`](workspace/02_projects/quanta_sim/ura_integration/official_tools.py) 保存当前帧预测至 `wallx/calls.jsonl`。[预抓取审核](workspace/02_projects/quanta_sim/e27_vla_review.py) 检查第一步、进近走廊、夹爪状态、观察臂和扫掠 | 预览发出零动作帧。E27 状态机里的 WALL-X 入口只覆盖审核后的自由空间对准。普通 `vla_act` 会重新推理并下发新动作块，审核后原块的实机复用尚未接入。 |
| 双臂几何 | [`PairedArmSweep.inspect`](workspace/02_projects/quanta_sim/e27_geometry.py) 将实测双臂关节与裸法兰一致性作为起点，逐步跟踪连续逆解并检查两臂、场地和持物的扫掠 | 输出间隙和关节余量。碰撞检查覆盖采样之间的保守余量。实际 EX001 解算分支与插值仍需用比赛机验证。 |
| 执行与回执 | [`OfficialControl`](workspace/02_projects/quanta_sim/official_control.py) 和 [relay](workspace/02_projects/quanta_sim/harness_bridge.py) 串行接收通用命令。同步协议用两臂各 32 行裸法兰位姿与夹爪值 | `move_relative` 是平移，通用 `grasp/release` 每次改变一步夹爪值。`client_completed` 由下一条观测触发，物理成功由新观测确认。E27 专用旋拧、腕部复位及试提候选仍为离线入口。 |
| 抓稳确认 | [`E27Workflow.begin/finish`](workspace/02_projects/quanta_sim/e27_workflow.py) 在对准后才接受抓取，要求同一目标、夹持事实和固定支撑场景 | 抓稳事实由调用方用当前观测提供。现场仍需确认实际开口、指面接触、玻璃外壳耐受与滑移。 |

## 3. 分段旋拧、腕部重抓与裁判干预

```mermaid
flowchart TD
    S1["当前目标仍咬合、夹爪夹稳；读取新腕姿"] --> S2["按现场旋向、螺距和段角生成螺旋候选"]
    S2 --> S3{"该段双臂扫掠与关节余量通过？"}
    S3 -->|否| S4["现场调整角度或审核重抓路径"]
    S4 -->|重新审核| S1
    S3 -->|通过| S5["任务阶段：转一段，保持另一臂和两只夹爪状态"]
    S5 --> S6["比较段前后灯泡标记或轴向上升"]
    S6 --> S7{"证据结果"}
    S7 -->|转角证实或在位轴向进展| S8{"下一段条件"}
    S7 -->|相互矛盾、遮挡| S9["该段待确认，补采或换观察视角"]
    S7 -->|夹持滑脱或旋向错误| S10["冻结后续排程，复核现场"]
    S8 -->|仍在位且余量足| S1
    S8 -->|仍在位但需释放腕部余量| S11["确认灯座仍托住灯泡后松爪"]
    S8 -->|接近脱出| S15["转入独立试提"]
    S11 --> S12["手指完全离开灯泡"]
    S12 --> S13{"有裁判干预？"}
    S13 -->|无| S14["空载复位腕部，按新高度重新对准重抓"]
    S14 --> S1
    S13 -->|有| S16["暂停新动作；等在途动作结束"]
    S16 --> S17{"手指清、灯座托住、停稳且队列空？"}
    S17 -->|等待或核验| S16
    S17 -->|具备| S18["裁判干预；结束后核验清场、重新定位和啮合"]
    S18 --> S14
```

| 环节 | 现有实现 | 判据及失败走向 |
| --- | --- | --- |
| 生成螺旋 | [`plan_turn`](workspace/02_projects/quanta_sim/e27_offline.py) 按 `一圈实测轴向行程 × 段角绝对值 ÷ 2π` 生成随旋拧的轴向位移。每个姿态用 `法兰位置 = 抓取中心 − 旋转后的抓取偏置` 回算 | 段角小于半圈，并受配置角度、轴向行程和法兰单步上限约束。预演保持观察臂和两只夹爪。角度目前由调用方选定，失败时可换较短参数重跑。 |
| 查真实进度 | [`assess_thread_turn`](workspace/02_projects/quanta_sim/e27_thread_evidence.py) / [`finish_observed_turn`](workspace/02_projects/quanta_sim/e27_workflow.py) 对齐段前段末的 ID 和版本，比较灯泡的可辨识标记、轴向上升和实际一圈行程 | 标记可见时才报告有向转角。仍咬合且轴向进展自洽时可继续规划。此时首段转动的评分仍待独立角度证据。轴对称外形和腕部角度无法直接数出灯泡转了几圈。 |
| 松爪、清指、复位、重抓 | [`OPEN_FOR_REGRASP → CLEAR_FINGERS → RESET_WRIST → ALIGN → GRASP`](workspace/02_projects/quanta_sim/e27_workflow.py) 把这些过程登记为独立状态 | 松爪前要确认灯泡仍由灯座支撑且处于啮合。清指后才允许卸载复位。腕部复位和重抓路径仍需现场审核，仓库只实现了这些阶段的证据门控及预抓取规划。 |
| A5 干预恢复 | [`pause_for_interference` / `interference_ready` / `resume`](workspace/02_projects/quanta_sim/e27_workflow.py) 分开“停止安排新动作”和“可以让裁判介入” | 暂停不取消已发动作块。裁判离场后，依据新观测确认停稳、清队、目标、当前高度与啮合并递增动作代号。同一固定灯座可继续沿用已标定轴线。 |

## 4. 试提、转运、松爪与验收

```mermaid
flowchart TD
    V1["疑似脱出，停转并保持夹持"] --> V2["保存试提前的 EX001 帧与灯泡标记"]
    V2 --> V3["按同一固定轴线生成独立的小幅试提候选"]
    V3 --> V4["对照试提后帧，量夹爪与灯泡位移、滑移和螺纹间隙"]
    V4 --> V5{"同一灯泡跟走，最低螺纹越口并超过误差？"}
    V5 -->|仍咬合且停稳| V6["回到旋拧"]
    V5 -->|遮挡或证据矛盾| V7["保持夹持，复核证据"]
    V5 -->|确认空提或滑移| V13["停止推进该回合"]
    V5 -->|通过| V8["输出脱出凭证，规划抬高、横移再下降"]
    V8 --> V9{"停稳，仍握住同一只灯泡？"}
    V9 -->|是，下一段| V8
    V9 -->|进入释放区| V10{"已托住或实测近底释放可行？"}
    V9 -->|不确定| V7
    V10 -->|待确认| V7
    V10 -->|通过| V11["松爪后核验已入托盘"]
    V11 --> V12["手指退清，观察放稳、无损和干扰物"]
    V12 --> V14["按规则写入回合结果"]
```

| 环节 | 现有实现 | 判据及失败走向 |
| --- | --- | --- |
| 独立试提 | [`plan_trial_lift`](workspace/02_projects/quanta_sim/e27_offline.py) 在轴向给出独立位移候选，姿态与夹持保持。[几何入口](workspace/02_projects/quanta_sim/e27_geometry.py) 用 `--plan-contact` 审核双臂和外露灯泡 | 与上一段随螺距产生的轴向上升分开记录。实际螺纹接触、卡牙和夹持力需实机证据。 |
| 脱出判定 | [`e27_release_replay.py`](workspace/02_projects/quanta_sim/e27_release_replay.py) 从前后标注画面测出夹爪和同一灯泡的轴向位移、滑移及最低螺纹到灯座口的距离 | 有可靠试提前后帧即可走有基准的判定。灯泡跟走、越口量扣除误差后仍超阈值，才输出 `release`。若证实仍咬合且停稳，可回到旋拧。灯座固定时可省略逐帧灯座位移量。 |
| 转运及放置 | [`plan_transfer_step`](workspace/02_projects/quanta_sim/e27_transfer.py) 分段抬高、移到托盘上方、降到近底。[`--plan-transfer`](workspace/02_projects/quanta_sim/e27_geometry.py) 校验脱出和持物包络 | 每段结束以新观测确认停稳且持物。近底时，核验已接触支撑，或该灯泡、姿态及托盘已实测允许低位释放，且落点包络在托盘内。近底凭证只适用于该帧。 |
| 确认入盘与放稳 | [`OPEN_AT_TRAY` / `VERIFY_PLACEMENT`](workspace/02_projects/quanta_sim/e27_workflow.py) 分开接受“已入盘”和“手指退清后已放稳” | 放稳、无损和干扰物未动由独立现场观测供给。连续视频的自动稳定判定暂未接入。 |

## 5. 控制权、记录与 A/B 验收

**控制权。** 同一时刻只允许一个 EX001 动作在途。状态机以当前观测版本、目标 ID、动作票据和代号推进。超时、断线或结果未知交回复核。回放或预览可读取同一帧，状态推进使用新帧。实机帧级取消、停稳与队列空的语义需用比赛端 client 确认。

**记录与回放。** 保留初始和结束场景、候选来源、拍摄与动作版本、轴线与标定来源、碰撞审查、旋拧标记、试提前后帧、入盘和放稳的证据。已实现离线入口如下，调用时从 `workspace/02_projects/quanta_sim` 进入：

```text
python e27_grounding.py grounding.json captures/calls.jsonl --index <采集序号>
python e27_geometry.py setup.json captures/calls.jsonl --index <采集序号> --search-grasps
python e27_geometry.py setup.json captures/calls.jsonl --index <采集序号> --plan-contact
python e27_release_replay.py probe.json captures/calls.jsonl
python e27_geometry.py setup.json captures/calls.jsonl --index <采集序号> --plan-transfer
```

| 场景 | 流程关键节点 | 判分与复核 |
| --- | --- | --- |
| A1 基础完成 | 夹稳 → 旋拧 → 试提 → 入盘 | 夹稳 2、脱出 4、入盘 3、无损 1。 |
| A2 分段旋拧 | 首段确认 → 松爪清指 → 复位重抓 → 继续旋拧 | 首段 2、重抓继续 3、脱出 3、入盘 2。 |
| A3 完整流程 | 真脱出 → 入盘且退爪后放稳 | 脱出 5、放稳 3、灯座未松 1、无损 1。灯座固定的任务条件与现场评分证据各自记录。 |
| A4 换位与加高 | 重标灯座与托盘 → 重选两臂和抓法 → 重审扫掠 | 与 A3 同分项。核验新位置的抓取、旋拧、复位和转运均可达。 |
| A5 裁判回拧 | 干预前停稳清指 → 裁判清场后重估 → 恢复后继续并脱出 | 恢复后脱出 5、放稳 3、无损 2。 |
| A6 相似灯泡 | 用灯座关系锁定目标 → 保护对象避碰 → 前后复核 | 脱出 4.5、入盘 2.5、相似灯泡未动 2、无损 1。 |
| B 榜备赛假设 | 换位和加高叠加拧紧、相似物或窄托盘；另演练裁判回拧后的重新定位 | 用新场景跑同一套流程，分别记录 WALL-X 参与对准和 Harness 选出的候选。按真实 B 题面确定评分。 |

评分逻辑见 [`score_a_case`](workspace/02_projects/quanta_sim/e27_workflow.py)，六题状态机回放见 [`test_e27_workflow.py`](workspace/02_projects/quanta_sim/test_e27_workflow.py)。实机前还要核对标定、明确 E27 专用动作的执行接入，并在受控场景中完成抓取、旋拧、脱出和放稳的现场验证。原始调研、B 榜预测和历次验证见 [协作记录](E27_CODEX_DEEPSEEK.md)。
