<h1 align="center">STM32F103C8T6 Car</h1>

<p align="center">差速底盘控制 · 编码器反馈 · FreeRTOS 轮速闭环</p>

<p align="center">
  <img src="https://img.shields.io/badge/MCU-STM32F103-22314E?style=flat-square" alt="STM32F103">
  <img src="https://img.shields.io/badge/Language-C-00599C?style=flat-square" alt="C">
  <img src="https://img.shields.io/badge/RTOS-FreeRTOS-555555?style=flat-square" alt="FreeRTOS">
  <img src="https://img.shields.io/badge/Interface-USART2-green?style=flat-square" alt="USART2">
</p>

<p align="center">
  <a href="#工程概览">工程概览</a> ·
  <a href="#快速开始">快速开始</a> ·
  <a href="#串口协议">串口协议</a> ·
  <a href="#文件结构">文件结构</a> ·
  <a href="#已知限制">已知限制</a> ·
  <a href="README_EN.md">English</a>
</p>

---

两轮差速底盘固件。STM32 通过 USART2 接收左右轮目标速度，根据编码器反馈分别调节两路 PWM。可与 [slam_car 的 ROS 2 底盘节点](https://github.com/kevintjq/slam_car/tree/main/src/control_car) 配合使用。

![差速底盘控制 · 编码器反馈 · FreeRTOS 轮速闭环](docs/architecture-zh.svg)

## 工程概览

| 模块 | 实现 |
| --- | --- |
| 指令接收 | USART2 中断逐字节接收，解析左右轮方向和速度 |
| 编码器 | TIM1 / TIM2 计数，计算并滤波轮速，累计两轮行程 |
| 速度控制 | 增量式 PI，当前增益 `Kp = 0.5`、`Ki = 0.05`、`Kd = 0` |
| 电机输出 | TIM3 通道 3、4 输出 PWM，GPIO 控制方向 |

FreeRTOS 时基为 1 kHz。编码器、速度控制和电机任务每轮各延时 20 个 tick（20 ms），实际周期还包括执行与调度时间。

## 快速开始

```bash
git clone https://github.com/kevintjq/stm32f103c8t6_car.git
cd stm32f103c8t6_car
```

用 STM32CubeMX 打开 [stm32f103c8t6_car.ioc](stm32f103c8t6_car.ioc) 查看外设配置。原工程使用 CubeMX 6.12.0、STM32Cube FW_F1 V1.8.5，目标工具链为 MDK-ARM V5.32。

**当前克隆不含可直接打开的 Keil 工程。** `MDK-ARM` 仅有 Git 引用，缺少子模块地址。可恢复原工程，或在副本中重新生成工程并核对自定义驱动、FreeRTOS 配置和编码器回调。直接覆盖 HAL 驱动可能丢失计数逻辑。

## 串口协议

USART2 使用 **115200 baud、8N1**。每帧连续发送 8 个 ASCII 数字，无分隔符。前四位控制左轮，后四位控制右轮。每组前两位为方向（`01` 正转、`02` 反转、其余为零目标），后两位为速度值（`00`–`99`）。

| 完整帧 | 左轮目标 | 右轮目标 |
| --- | --- | --- |
| `01100110` | 正向 10 | 正向 10 |
| `02050105` | 反向 05 | 正向 05 |
| `00000000` | 零 | 零 |

右轮符号补偿由固件处理。速度值需按实车标定，不能直接当作 m/s 或 RPM。

## 文件结构

| 路径 | 用途 |
| --- | --- |
| [`main.c`](Core/Src/main.c) | 外设初始化与任务创建 |
| [`ball.c`](Drivers/Car/ball.c) | 串口中断与控制帧解析 |
| [`encoder.c`](Drivers/Car/encoder.c) | 轮速滤波与行程计算 |
| [`pid.c`](Drivers/Car/pid.c) | 轮速控制 |
| [`Motor.c`](Drivers/Car/Motor.c) | PWM 限幅与方向控制 |
| [`stm32f1xx_hal_tim.c`](Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c) | 包含自定义编码器计数回调 |
| [`FreeRTOS/`](FreeRTOS/) | 内核与调度配置 |
| [`docs/`](docs/) | 中英文架构图 |

## 已知限制

- **断联风险**　固件没有独立的串口指令超时停车机制。通信中断后可能保留上一次目标速度。零目标指令不能替代独立急停。
- **帧同步**　非数字字节会清空未完成的帧。协议没有校验和，丢失数字可能导致后续帧错位。
- **硬件与许可**　仓库未提供接线图，请对照 [main.h](Core/Inc/main.h)、外设配置与实际 PCB 核对引脚。各第三方组件按随附许可使用，仓库未声明统一许可证。
