# 打包与校验

## 生成

```powershell
cd C:\Users\try\Documents\XR_hackerson
tar -czf quanta_handoff.tar.gz quanta_sim_docker
```

`tar`（Windows 10+ 自带）会保留目录结构；`.tar.gz` 到处都能解开。

## 解包

```powershell
tar -xzf quanta_handoff.tar.gz
cd quanta_sim_docker
# 然后按 START_HERE.md 第 1 节操作
```

## 包里有什么 / 没有什么

包含：

- 全部代码、文档、官方文档提取、少量仿真证据回合
- 官方 `x2robot-1.1.2` wheel（44 KB，在 `workspace/02_projects/quanta_sim/vendor/`）
- Dockerfile + compose + 构建脚本
- 实机 probe 原始数据（`evidence_real/`）

不包含：

- `keys/quanta_keys.env` 里的真实 key —— **打包前请确认已清空，或单独私发**
- 已构建的 Docker 镜像（约 4.7 GB）—— 在目标机重建
- `.work/` 下的两个 venv —— 在目标机重装
- 被删掉的 39 个测试回合（只保留 3 个作证据）

## 校验

```powershell
Get-FileHash quanta_handoff.tar.gz -Algorithm SHA256
```

解开后确认关键文件存在：

```powershell
Test-Path quanta_sim_docker\START_HERE.md
Test-Path quanta_sim_docker\REAL_ROBOT.md
Test-Path quanta_sim_docker\workspace\02_projects\quanta_sim\harness_bridge.py
Test-Path quanta_sim_docker\workspace\02_projects\quanta_sim\arm_frame_calibration.json
Test-Path quanta_sim_docker\workspace\01_sources\repos\X-Square-Robot__sdk_robot\urdf\quanta_x1\ex001_robot.urdf
```
