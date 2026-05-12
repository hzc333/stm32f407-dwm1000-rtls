# stm32f407-dwm1000-rtls

UWB RTLS project based on STM32F407, DWM1000, and FreeRTOS for anchor ranging, distance matrix collection, and broadcast synchronization.

## Overview

This project runs on the SKITH mainboard and builds a unified UWB RTLS network around STM32F407 + DWM1000.

Current focus:

- Anchor-to-anchor ranging using DS-TWR
- Local distance matrix maintenance on each node
- Matrix synchronization through UWB broadcast frames
- Serial output for on-board inspection and debugging

This repository is designed as an anchor-only RTLS system. Tag positioning is reserved in the codebase, but disabled by default.

## Key Features

- Single-firmware-per-role workflow for multiple anchors
- A0 initiator mode for network ranging coordination
- Responder mode for other anchors
- Anchor-anchor supplementary ranging support
- Distance matrix broadcast and merge logic
- Support for up to 8 anchors in configuration and frame layout

## Hardware

- MCU: STM32F407
- UWB module: DWM1000
- Board: SKITH mainboard
- RTOS: FreeRTOS
- HAL: STM32 HAL

## Repository Layout

- `Core/` - Application entry, HAL initialization, peripherals, and RTOS-related code
- `Example/` - DS-TWR examples, RTLS scheduling, and matrix logic
- `Dwm/` - Decawave driver and platform abstraction
- `Drivers/` - STM32 HAL / CMSIS support files
- `Middlewares/` - FreeRTOS sources
- `tools/` - Calibration and visualization utilities

## Build Environment

Typical setup:

- Keil MDK project: `MDK-ARM/GYRO.uvprojx`
- STM32F4 HAL and CMSIS environment
- FreeRTOS integration already included in the repository

## Configuration

Main configuration file:

- `Dwm/decadriver/node_config.h`

Important macros:

- `RTLS_ROLE`
- `RTLS_LOCAL_ANCHOR_INDEX`
- `RTLS_GATEWAY_ANCHOR_INDEX`
- `NUM_ANCHORS`
- `RTLS_ENABLE_TAG_NODES`
- `RTLS_ENABLE_POSITION`
- `RTLS_BROADCAST_INTERVAL_MS`
- `RTLS_MATRIX_TIMEOUT_MS`

Recommended anchor-only setup for a 4-anchor baseline:

```c
#define RTLS_ROLE RTLS_ROLE_ANCHOR_INITIATOR   // A0
#define RTLS_LOCAL_ANCHOR_INDEX 0
#define RTLS_GATEWAY_ANCHOR_INDEX 0
#define NUM_ANCHORS 4

#define RTLS_ENABLE_TAG_NODES 0
#define RTLS_ENABLE_POSITION 0
#define RTLS_REQUIRE_COMPLETE_MATRIX 0
#define RTLS_BROADCAST_INTERVAL_MS 200U
#define RTLS_MATRIX_TIMEOUT_MS 5000U
#define RTLS_RESPONDER_ANCHOR_POLL_INTERVAL_MS 700U
```

For responder boards, change:

```c
#define RTLS_ROLE RTLS_ROLE_RESPONDER
#define RTLS_LOCAL_ANCHOR_INDEX 1   // 2 / 3 / ... depending on the board
```

## Addressing

Default anchor short addresses:

```c
#define ANCHOR0_SHORT_ADDR 0xE1E0
#define ANCHOR1_SHORT_ADDR 0xE1E1
#define ANCHOR2_SHORT_ADDR 0xE1E2
#define ANCHOR3_SHORT_ADDR 0xE1E3
#define ANCHOR4_SHORT_ADDR 0xE1E4
#define ANCHOR5_SHORT_ADDR 0xE1E5
#define ANCHOR6_SHORT_ADDR 0xE1E6
#define ANCHOR7_SHORT_ADDR 0xE1E7
```

Each board must be flashed with the correct `RTLS_LOCAL_ANCHOR_INDEX` so the local address and antenna delay match the physical node.

## Build and Flash

1. Edit `Dwm/decadriver/node_config.h` for the target board role.
2. Open `MDK-ARM/GYRO.uvprojx` in Keil MDK.
3. Build the project.
4. Flash the generated firmware to the corresponding SKITH board.
5. Repeat for each anchor with its own role/index configuration.

## Runtime Flow

1. A0 starts as the initiator.
2. A0 polls other anchors using DS-TWR.
3. Responders answer the ranging exchange.
4. Responders may perform additional anchor-anchor ranging for non-gateway edges.
5. Each node updates its local RTLS matrix.
6. Matrix data is shared through broadcast frame `0x74`.
7. Nodes merge incoming matrix frames and print the current snapshot on UART.

## Serial Output

Common output patterns:

```text
RTLSI A0->A1
[RTLS] matrix rx
RTLSN L0(0xE1E0) E 0-1:0.596 0-2:0.971 0-3:1.004 1-2:0.178 1-3:0.220 2-3:0.117
```

Meaning:

- `RTLSI A0->A1` - A0 completed a ranging attempt to A1
- `[RTLS] matrix rx` - A node received and accepted a matrix broadcast
- `RTLSN ...` - Current matrix snapshot on that node

## Core Source Files

- `Example/ds_twr_anchor.c` - A0 initiator logic
- `Example/ds_twr_base.c` - responder logic and supplementary anchor-anchor ranging
- `Example/rtls_matrix.c` - matrix storage, broadcast encoding, broadcast parsing, and output
- `Example/rtls_schedule.h` - edge-based scheduling for initiator and responder polling
- `Dwm/decadriver/node_config.h` - role, address, antenna delay, and runtime policy configuration

## Notes

- The repository currently ships with anchor-only RTLS as the main workflow.
- Tag support and positioning hooks exist in the codebase, but they are disabled by default.
- The documented 4-anchor mode is the recommended baseline for first deployment.
- The current codebase also supports 5 to 8 anchors in configuration and frame handling, and this mode has been validated successfully on the network.

---

# 中文版本

## 概述

本项目运行在 SKITH 主板上，基于 STM32F407 + DWM1000 构建统一的 UWB RTLS 网络。

当前关注点：

- 使用 DS-TWR 进行 Anchor 间测距
- 每个节点维护本地距离矩阵
- 通过 UWB 广播帧同步矩阵
- 通过串口输出便于板上观察和调试

本仓库设计为 Anchor-only RTLS 系统。Tag 定位逻辑在代码中保留，但默认关闭。

## 主要功能

- 支持多块 Anchor 组成网络
- A0 作为 initiator 负责网络测距协调
- 其他 Anchor 作为 responder
- 支持 Anchor 间补充测距
- 支持距离矩阵广播与合并
- 配置和帧结构支持最多 8 个 Anchor

## 硬件平台

- MCU：STM32F407
- UWB 模块：DWM1000
- 主板：SKITH 主板
- RTOS：FreeRTOS
- 底层库：STM32 HAL

## 仓库结构

- `Core/` - 工程入口、HAL 初始化、外设和 RTOS 相关代码
- `Example/` - DS-TWR 示例、RTLS 调度和矩阵逻辑
- `Dwm/` - Decawave 驱动与平台抽象
- `Drivers/` - STM32 HAL / CMSIS 支持文件
- `Middlewares/` - FreeRTOS 源码
- `tools/` - 标定和可视化工具

## 编译环境

常见环境如下：

- Keil MDK 工程：`MDK-ARM/GYRO.uvprojx`
- STM32F4 HAL 与 CMSIS 环境
- 仓库中已包含 FreeRTOS 集成代码

## 配置说明

主要配置文件：

- `Dwm/decadriver/node_config.h`

常用宏包括：

- `RTLS_ROLE`
- `RTLS_LOCAL_ANCHOR_INDEX`
- `RTLS_GATEWAY_ANCHOR_INDEX`
- `NUM_ANCHORS`
- `RTLS_ENABLE_TAG_NODES`
- `RTLS_ENABLE_POSITION`
- `RTLS_BROADCAST_INTERVAL_MS`
- `RTLS_MATRIX_TIMEOUT_MS`

建议的 4 Anchor 稳定基线配置：

```c
#define RTLS_ROLE RTLS_ROLE_ANCHOR_INITIATOR   // A0
#define RTLS_LOCAL_ANCHOR_INDEX 0
#define RTLS_GATEWAY_ANCHOR_INDEX 0
#define NUM_ANCHORS 4

#define RTLS_ENABLE_TAG_NODES 0
#define RTLS_ENABLE_POSITION 0
#define RTLS_REQUIRE_COMPLETE_MATRIX 0
#define RTLS_BROADCAST_INTERVAL_MS 200U
#define RTLS_MATRIX_TIMEOUT_MS 5000U
#define RTLS_RESPONDER_ANCHOR_POLL_INTERVAL_MS 700U
```

响应端板子的配置示例：

```c
#define RTLS_ROLE RTLS_ROLE_RESPONDER
#define RTLS_LOCAL_ANCHOR_INDEX 1   // 根据实际板号改为 2 / 3 / ...
```

## 地址配置

默认 Anchor 短地址如下：

```c
#define ANCHOR0_SHORT_ADDR 0xE1E0
#define ANCHOR1_SHORT_ADDR 0xE1E1
#define ANCHOR2_SHORT_ADDR 0xE1E2
#define ANCHOR3_SHORT_ADDR 0xE1E3
#define ANCHOR4_SHORT_ADDR 0xE1E4
#define ANCHOR5_SHORT_ADDR 0xE1E5
#define ANCHOR6_SHORT_ADDR 0xE1E6
#define ANCHOR7_SHORT_ADDR 0xE1E7
```

每块板烧录时必须保证 `RTLS_LOCAL_ANCHOR_INDEX` 与实际板号一致，这样本机地址和天线延迟才会正确匹配。

## 编译与烧录

1. 修改 `Dwm/decadriver/node_config.h`，设置当前板子的角色
2. 在 Keil MDK 中打开 `MDK-ARM/GYRO.uvprojx`
3. 编译工程
4. 将生成的固件烧录到对应的 SKITH 主板
5. 每块 Anchor 都需要按自己的角色和编号单独烧录

## 运行流程

1. A0 启动为 initiator
2. A0 使用 DS-TWR 轮询其他 Anchor
3. 响应端完成测距应答
4. 响应端会对部分 Anchor-Anchor 边进行补测
5. 每块板更新本地 RTLS 距离矩阵
6. 通过 `0x74` 广播帧同步矩阵数据
7. 各节点合并收到的矩阵并通过串口输出当前快照

## 串口输出

常见输出示例：

```text
RTLSI A0->A1
[RTLS] matrix rx
RTLSN L0(0xE1E0) E 0-1:0.596 0-2:0.971 0-3:1.004 1-2:0.178 1-3:0.220 2-3:0.117
```

含义如下：

- `RTLSI A0->A1` - A0 完成了一次对 A1 的测距
- `[RTLS] matrix rx` - 节点收到并接受了一帧矩阵广播
- `RTLSN ...` - 当前节点持有的矩阵快照

## 核心源码文件

- `Example/ds_twr_anchor.c` - A0 initiator 逻辑
- `Example/ds_twr_base.c` - responder 逻辑和 Anchor-Anchor 补测
- `Example/rtls_matrix.c` - 距离矩阵存储、广播编码、广播解析和输出
- `Example/rtls_schedule.h` - initiator 与 responder 的边调度逻辑
- `Dwm/decadriver/node_config.h` - 角色、地址、天线延迟和运行策略配置

## 说明

- 当前仓库以 Anchor-only RTLS 作为主工作模式
- Tag 支持和位置解算接口已经保留，但默认关闭
- 4 Anchor 是推荐的稳定基线
- 5 到 8 Anchor 的配置和帧结构已经支持，并且已经在网络中验证成功
