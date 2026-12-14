# esp32_can_lab — ESP32-S3 TWAI/CAN 回环试验台

> YD-ESP32-S3-N16R8 上用片内 TWAI 做 CAN 收发闭环试验台：周期发帧、自己收回、逐帧校验内容与延迟；带网页控制台实时观察计数、链路健康、吞吐曲线与收发流水，参数（波特率 / ID / 周期 / 过滤器 / 模式）可在运行时改，不用重新烧录。

## 特性

- **TWAI 驱动**：ESP-IDF 新 `esp_twai` 驱动，`enable_self_test` + `enable_loopback` 同时置位才能回环（两者缺一不可，且 TX↔RX 需物理短接 GPIO4↔GPIO5，一根杜邦线即可）
- **参数可调**：波特率 125k / 250k / 500k / 1M 可切；ID、周期、过滤器、模式（loop / bus）运行时改
- **网页控制台**：PC 侧 `tools/can_lab_server.py` 起 HTTP 服务，串口桥接板子；页面显示收发计数、链路健康、吞吐曲线、收发流水
- **双节点仪表盘**：`tools/can_dual_dashboard.py` 同时监控 F103 与 ESP32 两端（配 STM32 工程 `f103_can_loopback`）
- **日志解析回归**：`tests/test_parse_log.py` 63 项断言

## 硬件接线

| 项 | 值 |
|---|---|
| 板卡 | YD-ESP32-S3-N16R8（ESP32-S3-WROOM-1-N16R8，16 MB Flash + 8 MB PSRAM） |
| CAN 外设 | TWAI（单控制器），TX=GPIO4，RX=GPIO5 |
| 串口 | CH343P → 115200 8N1 |
| 跳线 | GPIO4 ↔ GPIO5 短接（必需） |
| 收发器 | loop 模式不需要；bus 模式需 SN65HVD230 等 |

## 快速开始

```powershell
# 编译、烧录、监视（脚本里路径按本机 Arduino IDE 安装位置调整）
.\build.ps1
.\upload.ps1
.\monitor.ps1
# 网页控制台
python .\tools\can_lab_server.py
```

## 目录

| 路径 | 说明 |
|---|---|
| `esp32_can_lab.ino` | 主 sketch：周期发送、回环校验、串口日志、命令解析 |
| `can_lab.h` / `can_lab.cpp` | 驱动层：TWAI 生命周期、收发、统计、错误监督 |
| `build.ps1` / `upload.ps1` / `monitor.ps1` | 一键编译/烧录/串口监视 |
| `tools/` | PC 侧服务器、网页控制台、双节点仪表盘 |
| `tests/test_parse_log.py` | 日志解析离线回归 |
| `docs/` | 控制台界面截图（8 张：总览、面板、仿真、顶栏、控制台、终版、串口不可用等） |
| `说明.md` | 设计、引脚、实测数据（完整版） |
| `过程记录.md` | 开发过程、坑与修复 |

## 关键结论

ESP32-S3 **没有**零器件纯软件 CAN 回环：TWAI 的 loopback 只表示"允许收自己发的帧"，物理上没有回路就收不到；还必须有 self_test 免 ACK，否则控制器会因无应答反复重发并进入 error-passive。

## 相关工程

- STM32 对端：`https://github.com/windnight123/f103_can_loopback`
- 自行车监看系统：`https://github.com/windnight123/f103_bicycle`

## 说明

> 构建脚本中的 `D:\Arduino IDE\...` 是本机 Arduino IDE 安装路径，使用时请按自己的环境调整。