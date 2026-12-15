# 早期固件（1.1.0 ~ 1.4.26）

本目录收纳 2026-12-15 从本机 Codex 备份（`C:\Users\Administrator\AppData\Local\CodexIoT`）找回的 1.4.27 之前各版本快照。仓库原本从 1.4.27（`04-ESP32-S3巡线固件`）开始归档，更早版本没有进入过 git；这里按原样补回，均未改动内容。

## 完整快照（含 main 源码与固件四件套）

| 版本 | 曾用快照目录 | 提示 |
|---|---|---|
| 1.1.0 | `trail-car-esp32s3` | 最早的 ESP32-S3 工程（19 文件，固件取自 build/） |
| 1.4.6-oppo-test | `trail-car-before-mcpwm-20261211-081819` | MCPWM 舵机 |
| 1.4.7-oppo-test | `trail-car-before-live-speed` | 在线速度 |
| 1.4.9-oppo-test | `trail-car-before-tight-turn-20261211-094707` | 急弯 |
| 1.4.11-oppo-test | `trail-car-before-edge-recovery-20261211-102514` | 边缘回找 |
| 1.4.12-oppo-test | `trail-car-before-drift-20261211-105927` | 漂移 |
| 1.4.13-oppo-test | `trail-car-before-countersteer-20261211-111034` | 反打 |
| 1.4.14-oppo-test | `trail-car-before-encoder-fallback-20261211-112850` | 编码器回退 |
| 1.4.19-oppo-test | `trail-car-before-high-speed-20261211-133020` | 高速 |
| 1.4.20-oppo-test | `trail-car-before-ai-20261211-141738` | AI 接入 |
| 1.4.21-ai-ab | `trail-car-before-ai-observer-20261211-151952` | AI A/B |
| 1.4.22-ai-observer | `trail-car-before-real-data-20261211-154921` | AI 观测者 |
| 1.4.23-ai-real-track | `trail-car-before-diff-assist-20261211-162125` | AI 真车模型 |
| 1.4.24-ai-rear-assist | `trail-car-1.4.25-fast-entry/baseline` | AI 后轮辅助 |
| 1.4.25-fast-entry | `trail-car-1.4.26/baseline` | 快速入弯 |
| 1.4.26-track-recovery | `trail-car-1.4.27/baseline` | 赛道恢复 |

## 部分快照（`部分快照/` 下，内容不全）

| 版本 | 内容 |
|---|---|
| 1.4.10-oppo-test | 仅 CMakeLists / README / sdkconfig.defaults / 固件四件套，无 main 源码 |
| 1.4.17-oppo-test（gpio-readback） | 仅 board.c / board.h / board_regression.c / idf_stub.h / setup_web.c 等片段，无固件 |
| 1.4.17-oppo-test（single-input-pwm） | 仅 board.c / board_regression.c / CMakeLists / README / trail_car.bin |
| 1.4.18-oppo-test（single-input-pwm-bench） | 仅 board.c / board_regression.c / CMakeLists / README / trail_car.bin |

## 未找到快照的版本

- 1.2.x、1.3.x（早期 gpio-test 阶段，仅存在于 Codex 会话记录）
- 1.4.0、1.4.1、1.4.2、1.4.3、1.4.4、1.4.5
- 1.4.8、1.4.15、1.4.16

上述版本没有独立备份目录（会话日志中存在版本号与构建记录，但没有留下可恢复的工程快照）。若以后找回，再补入本目录。
