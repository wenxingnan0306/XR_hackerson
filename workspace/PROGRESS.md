# 研究进度（由研究 Agent 维护）

状态取值：`todo`、`doing`、`done`、`blocked`。每次会话结束前更新本文件。

## 阶段

| 阶段 | 内容 | 依据文件 | 状态 | 主要产出 |
|---|---|---|---|---|
| P0 | 官方材料就位 | — | done（用户，2026-11-24） | `自变量黑客松官方/` |
| P1 | 任务 A：全景与项目核实（下载、克隆、登记版本、术语表、模块地图、项目筛选） | `task_A_landscape.md` | done（2026-11-24） | `03_concepts/glossary.md`，`04_comparison/` 下的全景与筛选文件，各项目 `00_identity.md` |
| P2 | 任务 B 试点：uni-robot-agent。**CHECKPOINT** | `task_B_source_dissection.md` | done（2026-11-24） | `02_projects/uni-robot-agent/` 12 文件包 |
| P3 | 任务 B 比赛锚点：官方 demo、wall-x（模型侧） | `task_B_source_dissection.md` | done（2026-11-24） | `02_projects/official-demo/`、`02_projects/wall-x/` |
| P4 | 任务 B：The Harness、EmbodiedSkills、RAX | `task_B_source_dissection.md` | done（2026-11-24） | 三个项目包 |
| P5 | 任务 C 赛前版，加交接 v1。**CHECKPOINT** | `task_C_competition_adaptation.md`、protocol 第 10 节 | done（2026-11-24，待用户确认） | `04_comparison/competition_*`、`06_handoff/READ_ME_FIRST.md` |
| P6 | 任务 B：ASPIRE（完整）、CaP-X（专项）、OpenRAL（专项） | `task_B_source_dissection.md` | done（2026-11-24） | 三个项目包各 13 文件 |
| P7 | 任务 D：跨项目机制专题 | `task_D_mechanism_studies.md` | done（2026-11-24） | `03_concepts/` 13 个专题 + README |
| P8 | 更新任务 C，最终校验，交接 v2 | protocol 第 8、10 节 | done（2026-11-24） | `05_evidence/validation_report.md`、`06_handoff/` |

## 项目状态

| ID | 项目 | 仓库 | 目标深度 | 02_projects 目录 | 身份核实 | 源码解剖 | 备注 |
|---|---|---|---|---|---|---|---|
| OFF | 官方材料（指南、API 文档） | 本地 `自变量黑客松官方/` | 全文精读 | — | done（全文精读） | — | 用于任务 C 的约束 |
| DEMO | 官方 participant-guide demo | 本地 `自变量黑客松官方/participant-guide-demo/` | 逐行 | `official-demo` | done | done（2026-11-24） | 比赛 harness 的骨架 |
| WALLX | WALL-OSS / wall-x | X-Square-Robot/wall-x | 模型侧专项 | `wall-x` | done | done（2026-11-24） | 主办方模型的开源版本，与 API 的版本关系待核实 |
| URA | uni-robot-agent | Open-RUA/uni-robot-agent | 完整（试点） | `uni-robot-agent` | done | done（2026-11-24） | 用户指定重点；P2 CHECKPOINT 已完成 |
| THH | The Harness | EvolvingLMMs-Lab/the-harness | 完整 | `the-harness` | done | done（2026-11-24） | |
| EMS | EmbodiedSkills | ZJU4EmbodiedAI/EmbodiedSkills | 完整 | `embodiedskills` | done | done（2026-11-24） | |
| RAX | RAX | robot-agent-exploration/rax，以及 skills-lib | 完整 | `rax` | done | done（2026-11-24） | Memory 与 Skill 积累 |
| ASP | ASPIRE | NVlabs/ASPIRE | 完整 | `aspire` | done | todo | |
| CAPX | CaP-X / CaP-Agent0 | capgym/cap-x | 专项 | `cap-x` | done | todo | |
| ORAL | OpenRAL | OpenRAL/openral | 专项 | `openral` | done | todo | |

## P1 交付摘要（2026-11-24）

- 9 个项目身份卡（`00_identity.md`）、9 个项目 README/论文/官方材料快照进入 `01_sources/`。
- `03_concepts/glossary.md`：44 个术语五点速查 + 8 个重点辨析 + 比赛接口映射。
- `04_comparison/landscape.md`：三层路线、项目对照、六条关键分歧、六个经典源头、3 个新候选、比赛缺口。
- `04_comparison/module_map.md`：A-L 十二模块、项目×模块覆盖表、函数级学习样本索引、覆盖缺口。
- `04_comparison/project_matrix.md`：16 维 × 9 项目，状态 + claim/Q-ID。
- `04_comparison/core_innovations.md`：29 项机制清单（A/B/D 分级）+ 7 项详细拆解。
- `04_comparison/deep_reading_plan.md`：P2-P8 每项目 3-6 个子系统与必答问题。
- `05_evidence/`：38 条来源、81 条 claim、8 个仓库版本、15 条未核实问题、自动校验报告。

P1 的边界：官方 demo 按用户要求逐行读；其余仓库只读顶层目录/接口，不展开调用链。大多数 claim 是 B/C/U，A 级只用于可打开的接口/循环。P2 开始逐项目深读，先做 URA（CHECKPOINT）。

## P2 交付摘要（2026-11-24，CHECKPOINT）

- `02_projects/uni-robot-agent/` 12 文件包完成：身份、来源地图、完整链路、Skill/原语、运行时循环、记忆/上下文、模型接入、预处理/adapter、验证/恢复/安全、12 段关键代码、贡献可信度、WALLX 迁移、开放问题。
- 新增 35 条 URA claim（总计 116，A 52/B 50/D 11/U 3），全部经 `python3 -I tools/validate_evidence.py --root .` 校验为 0 ERROR/0 WARNING。
- 关键结论：URA 是“3 tool profile × 2 interaction mode”，不是四并列模式；Session 拥有回合生命周期，agent 只做 MCP 工具调用；同 episode 物理动作 FIFO 独占；Hybrid 每 chunk 重观测、reviewer 只批前缀；Actor 用 sequence+receipt 至多一次；finish ≠ success；比赛只能借架构，不能复用执行器。
- 未解决：planner 真实延迟、reviewer 质量、真机评分是否盲评、训练管线、双臂同步等，登记为 Q-16..Q-27（其中 Q-08/Q-16/Q-20/Q-27 resolved）。
- 下一步：等用户确认后进入 P3（官方 demo + wall-x）。**CHECKPOINT：不自动进入 P3。**

## 阻塞与待用户处理

- （空）

## 待向主办方确认（从 `00_requirements/competition_constraints.md` 第 7 节同步，研究中发现新问题时追加）

- 见该文件。

## P3 交付摘要（2026-11-24）

- `02_projects/official-demo/`：13 文件包；10 段关键代码；结论是同步中继、每会话独立状态、每 N 请求重规划、动作原字节透传、无停止/动作后处理、1011 关闭不重放。
- `02_projects/wall-x/`：13 文件包；10 段关键代码；结论是 serving 只做动作生成，base64 解码、按 robot_type 选 preprocessor、flow 真 batch/其他逐样本、序列化插值固定 1、无 episode 状态/安全层。
- 新增 DEMO 4 条、WALLX 10 条 claim；迁移评级见各 `11_transfer_to_wallx.md`。

## P4 交付摘要（2026-11-24）

- `02_projects/the-harness/`：13 文件包；持久对话 + 任务引擎 + workspace 进程组；不是机器人 runtime。
- `02_projects/embodiedskills/`：13 文件包；五阶段候选选择，5 提案硬约束，无跨 episode 记忆，无许可证。
- `02_projects/rax/`：13 文件包；main 只是索引，12 个通用技能 + 分层安装，代码在 11 个环境分支。
- 新增 THH 8 条、EMS 8 条、RAX 7 条 claim；合计 153 claims（A 78/B 55/D 16/U 4）。

## P5 交付摘要（2026-11-24，CHECKPOINT）

- `04_comparison/competition_adaptation_matrix.md`：项目×机制 A/B/C/D 矩阵。
- `04_comparison/competition_capability_boundary.md`：能力边界图 + 逐项说明。
- `04_comparison/competition_module_options.md`：task_C 第 3 节 11 个问题的方案对比。
- `04_comparison/competition_harness_candidates.md`：H0–H4 五个组合方案（数据流 + 运行时 + 源码链接）。
- `04_comparison/competition_experiment_plan.md`：E0–F 实验阶梯 + JSONL 日志 schema。
- `04_comparison/competition_mvp_build_order.md`：以 demo 为基础的 7 步开发顺序。
- `04_comparison/questions_for_organizers.md`：Q-55..Q-79（协议/能力/评测）。
- `04_comparison/long_term_architecture.md`：L0–L7 长期分层。
- `06_handoff/READ_ME_FIRST.md`：交接 v1。
- 校验：0 ERROR/0 WARNING（153 claims，A 78/B 55/D 16/U 4）。

## 阻塞与待用户处理（P5）

- P5 是 CHECKPOINT：等用户明确说“继续”后再进入 P6（ASP/CAPX/ORAL）。
- 需主办方确认的问题见 `04_comparison/questions_for_organizers.md`；未确认前不进入动作修改/RTC/停止相关实现。



## P8 最终状态（2026-11-24）

- 复核修正：P5 七项问题全部处理（证据等级、request_index、表述、review_targets、Desktop 冲突、WALLX 子任务、THH runtime 重写）。
- 校验：0 ERROR / 0 WARNING；166 claims（A 86/B 60/D 16/U 4）；38 sources；8 repos。
- 交付：9 个项目包、13 个机制专题 + README、8 个比赛文档、交接 v2、review_targets、validation_report。
- 提交：见 `git log`；P8 提交为最终提交。

## 仿真准备（2026-11-26，进行中）

范围为 D1、D2、D3。官方 URDF 已下载并完成 MuJoCo 静态加载 [C-QSDK-001]。独立环境已安装 Harness 与 MuJoCo。控制、任务场景、评测和 WALL-X 接入尚未完成。

### 仿真准备续

D1 的简化初始布局已编译和静态渲染，使用未测量的临时代用物体。D2 的开源灯泡资产候选已登记 [C-CBENCH-001, C-HIVE-001]。运动控制、夹爪联动、三路相机、D2/D3、评分及 API 联调待完成。

### 仿真控制探针

用户提供自有 API 凭证并授权联调，WALL-X 握手成功。D1 场景加入实验驱动、夹爪联动、三路相机及 Case 1 计分，2 项测试通过。自碰撞关闭且参数未经实机校准，D2/D3、Agent 接入、API 推理及动作执行尚未完成。

## 仿真集成完成（2026-11-27）

用户要求“直接可以打开 uni robot agent 框架，并在杂活研究院的几个 demo 场景上做仿真实验”。本轮把仿真、URA 和 WALL-X 接到了同一条链路。

### 已完成

- `02_projects/quanta_sim/quanta_sim/`：官方 URDF -> MuJoCo 机器人、TCP site、H 夹爪映射、三路相机、数值 IK、`QuantaBackend`（URA 环境协议）、D1/D2/D3 场景与 Case 1-3 计分。
- `ura_integration/quanta_bridge.py` + `run_quanta.py`：不修改上游 checkout，注册 `quanta_sim` 集成并转发 URA CLI。
- `demo.py`：通过真实 URA `Session`/`ToolClient` 执行确定性策略；D1/D2/D3 各 Case 1-3 共 9 个回合均 10.0/10、`task_success=true`（结果在 `results/`）。
- `viewer.py`：MuJoCo 交互查看器；`wallx_smoke.py`：WALL-X 握手、推理、G->H TCP 换算、8 帧执行。
- WALL-X 2026-11-27：握手成功；metadata 未给 `model`/`model_version`，`action_horizon=32`、`row_dt_s=0.0337`；冷启动约 5.2 s、预热约 61-69 ms；执行 8 帧无协议错误但 D1 分数 0（合成图像不在训练分布）。
- 证据：新增 C-QSIM-001..010；`results/` 保留 9 个 `native_outcome.json` 与 WALL-X 冒烟 JSON；`02_projects/quanta_sim/README.md` 记录保真边界。
- 校验：`python3 -I tools/validate_evidence.py --root .` = 0 ERROR / 0 WARNING；179 claims；5 项本地单元测试通过。

### 未完成 / 边界

- D1/D2/D3 Case 4-6（位置泛化、人为干扰、相似物）未实现。
- 机械臂为运动学驱动，抓取为吸附式；自碰撞关闭；D2 螺纹和 D3 袋子是任务级/刚性代理。不能用于真机安全、增益整定或碰撞验证。
- G 夹爪 USD 已在 Isaac Sim 中加载并验证关节，但尚未合并进 MuJoCo 场景；当前 MuJoCo 用 H 夹爪。
- LLM planner 在同一场景的自主成功率尚未统计；本机 Codex SDK 用 `gpt-6.2-sol`/`gpt-5.6-sol` 启动后 turns=0（session ended without output），需要配置 provider URL/API key。WALL-X 的真实任务成功率未验证。
- Blender 资产已接入（`blender/make_assets.py`、`assets/*.obj`）：视觉网格 + 第 3 组隐藏碰撞代理；物理仍是 primitive 代理。
- Web GUI（`gui.py`，http://127.0.0.1:8890）与 MuJoCo 桌面查看器均可用；GUI 三路相机 800×600。
- URA 原生 dashboard 可用：`ura_monitor_demo.py` 启动上游 `LiveMonitor`，在 http://127.0.0.1:8770 显示同一个 quanta_sim 回合；D1 Case 1 记录 status=success、70 步、10.0（`results/ura_monitor_d1.json`）。
- `install_native.py` 在 venv 写入 sitecustomize，使上游 `uni-robot-agent` 直接识别 `--integration quanta_sim`；原生回放用 `uni-robot-agent monitor --run-dir`。
- 原生 LLM：用本机 DeepSeek Responses 端点（`--provider-url https://api.ikuncode.ai/v1 --provider-profile passthrough.responses --model deepseek-v4.1-flash`）跑 `uni-robot-agent run --monitor`；dashboard 显示 LLM reasoning、`read_skill`、`capture_scene` 和多次 `move`（运行中快照 `results/ura_llm_live.json`）。
- API key 输入：`set_keys.py`（终端）与 `keys_ui.py`（本地网页，8891），写入 `.work/quanta_keys.env`（600）；`run_lab.sh` 统一导出 LLM/VLA key。
- Docker 交接包：`dist/quanta_sim_docker.tar.gz`（自包含 URDF、URA、项目、Dockerfile）、`dist/quanta_sim_handoff/`（项目快照、git bundle、脱敏会话）；本机无 Docker socket 权限，未实际 build。

### 复现命令

```bash
cd /data/Harness
.work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/demo.py --task D1 --case 1
.work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/viewer.py --task D1 --case 1
cd 02_projects/quanta_sim && ../../.work/quanta-sim-env/bin/python -B -m unittest test_quanta_sim -v
```
