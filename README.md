# BusStopMonitor

基于 STM32F103C8T6 与 NB-IoT（BC260Y）的公交站台候车环境与拥挤度监测系统。

## 功能概述

- **光照**：光敏传感器 AO → PA0（ADC1_IN0），换算为 0~1000 相对光照度 `lux = (4095 - adc) * 1000 / 4095`
- **声音**：声音传感器 OUT → PA1（ADC1_IN1），采样 100 次取峰峰值 `pp = max - min`
- **NB-IoT**：BC260Y 通过 USART2（PA2/PA3，9600）接入，MQTT 连接 OneNET，每 10 秒上报一次物模型 7 属性
- **7 个物模型属性**：temperature / humidity / dust / noise / light / people / congestion
  - temperature、humidity、dust 暂用占位值（25.0 / 60.0 / 35.0），后续接入 DHT11、GP2Y1010
  - people、congestion 目前由声音峰峰值阈值估算，后续接入 LD2450 雷达测人数

## 拥挤度判定（实测标定 2026-12-22）

| 声音峰峰值 pp | people | congestion | 含义 |
|---|---|---|---|
| pp < 400 | 1 | 0 | 安静 / 空闲 |
| 400 ≤ pp < 800 | 3 | 1 | 适中 |
| pp ≥ 800 | 6 | 2 | 拥挤 |

噪声换算：`noise_db = 30 + pp / 50`（范围 30~100 dB）

## 硬件引脚分配

| 模块 | 模块引脚 | 接到 | 板子位置（顶排从左数） |
|---|---|---|---|
| ST-Link V2 | 3V3 / SWCLK / SWIO / GND | P2 四针 | 烧录用 |
| CH340 | 3V3 | 3.3V | 顶排 ③ |
| CH340 | GND | GND | 顶排 ① |
| CH340 | TXD | PB11（USART3_RX） | 顶排 ⑤ |
| CH340 | RXD | PB10（USART3_TX） | 顶排 ⑥ |
| CH340 | 5V | BC260Y 的 VCC | — |
| 光敏模块 | VCC / GND | 3.3V / GND | — |
| 光敏模块 | AO | PA0（ADC1_IN0） | 顶排 ⑯ |
| 声音模块 | VCC / GND | 3.3V / GND | — |
| 声音模块 | OUT | PA1（ADC1_IN1） | 顶排 ⑮ |
| BC260Y | VCC | CH340 的 5V | — |
| BC260Y | GND | GND（与 STM32 共地） | — |
| BC260Y | RX | PA2（USART2_TX） | 顶排 ⑭ |
| BC260Y | TX | PA3（USART2_RX） | 顶排 ⑬ |

> 注意：ST-Link 与 CH340 的两路 3.3V 不能同时接到板子（会互相灌电流）；烧录时要把 CH340 的 3V3 线、以及借在 P2 3V3 上的声音模块 VCC 拔掉。

## 工程结构

- `CORE/`：CMSIS 内核文件与启动文件
- `FWLIB/`：STM32F10x 标准外设库
- `SYSTEM/`：延时函数
- `USER/main.c`：主程序（USART3 调试打印、USART2 BC260Y AT 驱动、ADC 采集、OneNET MQTT 上报）
- `USER/BusStopMonitor.uvprojx`：Keil MDK 工程

## 开发环境

- Keil MDK 5（ARMCC V5.06）
- STM32F10x 标准外设库（StdPeriph Driver）
- STM32F103C8T6 最小系统板
- 串口调试：115200 8N1（XCOM）

## OneNET

- 产品 / 设备：`7RHxUfMWFA` / `busstop001`
- 平台：`mqtts.heclouds.com:1883`，MQTT 3.1.1
- 上报 topic：`$sys/7RHxUfMWFA/busstop001/thing/property/post`
- 设备鉴权信息写在 `USER/main.c` 顶部，公开仓库下建议替换成自己的设备三元组