# reBot B601-RS & B601-DM Workflow Guide

> **Note: All reference documents are beta versions and for reference only. If you have any questions or encounter issues, please contact Seeed for support.**

To let the agent help you initialize the robotic arm, copy the prompt below and send it to your agent:

## Quick Start

### English

```
Please follow the workflow in AGENTS.md (https://github.com/sweatybridge/reBot-B601-Agent-Guide/blob/main/en/AGENTS.md) to help me initialize the robotic arm.
```

- [AGENTS Workflow](en/AGENTS.md) — Complete robotic arm initialization workflow
- [Environment Setup](en/references/setup-environment.md) — Python, motorbridge, platform config
- [CAN HAT Setup](en/references/setup-can-hat.md) — Raspberry Pi + MCP2515 CAN HAT (SPI)
- [Demo Development & Validation](en/references/demo-validation-pi-zero.md) — Building and validating a motion demo on a Pi Zero W
- [Write Motor ID](en/references/write-motor-id.md) — Set motor IDs 1–7
- [Zero Calibration](en/references/write-motor-zero.md) — Calibrate motor zero positions
- [Examples](examples/README.md) — `edge-rust/` (Pi), `host/` (workstation) and `trajectories/` code, including the measured trajectory pipeline
- [Phone Capture](examples/host/docs/phone-camera.md) — a phone browser or a fixed camera as a calibrated sensor: tap an object in the phone or workstation view and the arm plans to it, with no tag in the scene on a fixed mount
- [Kitchen Deployment Manuals](manuals/README.md) — three kitchen layouts, optional hood or under-cabinet cameras, and 15 mess-cleaning scenarios for the B601-RS
- [X-Harness Benchmarks](examples/host/docs/xharness-benchmarks.md) — 3-stage adoption of `x-as-policies` (`mock`, `maniskill`, `simpler`, `robocasa`, and `rebot_b601` 15 kitchen messes + `.npz` replay)

### 中文

```
请参考 AGENTS.md（https://github.com/sweatybridge/reBot-B601-Agent-Guide/blob/main/zh/AGENTS.md）中的流程，帮助用户完成新机械臂的初始化。
```

- [AGENTS 工作流](zh/AGENTS.md) — 机械臂初始化完整流程
- [环境初始化](zh/references/setup-environment.md) — Python、motorbridge、平台配置
- [CAN HAT 配置](zh/references/setup-can-hat.md) — 树莓派 + SPI 接口 MCP2515 CAN HAT
- [演示开发与验证](zh/references/demo-validation-pi-zero.md) — 在 Pi Zero W 上构建并验证运动演示
- [写入电机 ID](zh/references/write-motor-id.md) — 写入电机 ID 1–7
- [零点校准](zh/references/write-motor-zero.md) — 校准电机零点
- [示例](examples/README.md) — `edge-rust/`（树莓派）、`host/`（工作站）与 `trajectories/` 代码，含实测轨迹流水线
- [手机拍摄](examples/host/docs/phone-camera.md) — 手机浏览器或固定相机作为标定传感器：在手机或工作站画面中点选目标，机械臂即规划到位；固定安装时场景无需标签
- [厨房部署手册](manuals/README.md) — 3 种厨房布局与 15 种清理场景（英文）


