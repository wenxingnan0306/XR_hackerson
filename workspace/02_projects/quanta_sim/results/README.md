# 仿真回合结果

这些文件是 `demo.py` 通过 uni-robot-agent `Session` 跑完后保存的
`native_outcome.json` 副本。它们不是 WALL-X 的任务结果，也不是真实机器人
实验；证据等级按本地实验记录（C）处理。

运行环境：`/data/Harness/.work/quanta-sim-env/bin/python`，MuJoCo 3.3.2，
URA 0.2.0（`01_sources/repos/Open-RUA__uni-robot-agent`，commit 见
`05_evidence/repository_versions.json`）。策略是 `demo.py` 里的确定性脚本，
没有调用 LLM。

| 文件 | 任务 | Case | 分数 | task_success | 备注 |
|---|---|---|---|---|---|
| `d1_case1.json` | D1 | 1 | 10.0 | true | 螺丝套装 + 双面胶入 A 篮 |
| `d1_case2.json` | D1 | 2 | 10.0 | true | 2 剪刀 + 2 剥线钳入 A 篮 |
| `d1_case3.json` | D1 | 3 | 10.0 | true | 两篮各 8 件完整配套 |
| `d2_case1.json` | D2 | 1 | 10.0 | true | 约 1 圈后旋下，入垫圈 |
| `d2_case2.json` | D2 | 2 | 10.0 | true | 分段旋转累计 12.596 rad，入垫圈 |
| `d2_case3.json` | D2 | 3 | 10.0 | true | 完全旋下，灯座未动 |
| `d3_case1.json` | D3 | 1 | 10.0 | true | 旧袋入托盘，纸团未洒 |
| `d3_case2.json` | D3 | 2 | 10.0 | true | 新袋入桶且覆盖桶沿 |
| `d3_case3.json` | D3 | 3 | 10.0 | true | 旧袋 + 新袋完整更换 |
| `wallx_smoke_d1.json` | D1 | 1 | 0.0 | n/a | WALL-X 接口冒烟；执行 8 帧，任务未完成 |

脚本结果的证据等级是 C：[C-QSIM-006]。WALL-X 记录对应 [C-QSIM-007] 与
[C-QSIM-008]；“接口跑通不等于任务会做”的边界见 [C-QSIM-010]。

## WALL-X 冒烟记录

`wallx_smoke_d1.json` 包含：

- 握手 metadata 摘要：`env=x2robot`、`action_horizon=32`、
  `row_dt_s=0.0337`、`trained_max_inference_delay=4`；没有 `model` 和
  `model_version` 字段（与官方文档不一致）。
- 一次推理的耗时、返回的 32 帧形状、首帧左右 TCP 位置和夹爪值。
- 执行前 8 帧后的 D1 分数（0.0）。

这只能证明协议、序列化和 G→H 工装换算能跑通，不能证明 WALL-X 在这些
合成图像上会完成任务。

## 重新生成

```bash
cd /data/Harness
for t in D1 D2 D3; do for c in 1 2 3; do
  .work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/demo.py --task $t --case $c
done; done
```

每个回合会写到 `.work/quanta-runs/<task><case>_<timestamp>/`；把最新
`session/*/native_outcome.json` 复制回本目录即可。
