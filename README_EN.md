<h1 align="center">STM32F103C8T6 Car</h1>

<p align="center">Differential drive · Encoder feedback · Closed-loop speed control with FreeRTOS</p>

<p align="center">
  <img src="https://img.shields.io/badge/MCU-STM32F103-22314E?style=flat-square" alt="STM32F103">
  <img src="https://img.shields.io/badge/Language-C-00599C?style=flat-square" alt="C">
  <img src="https://img.shields.io/badge/RTOS-FreeRTOS-555555?style=flat-square" alt="FreeRTOS">
  <img src="https://img.shields.io/badge/Interface-USART2-green?style=flat-square" alt="USART2">
</p>

<p align="center">
  <a href="#overview">Overview</a> ·
  <a href="#getting-started">Getting started</a> ·
  <a href="#serial-protocol">Serial protocol</a> ·
  <a href="#repository-layout">Repository layout</a> ·
  <a href="#limitations">Limitations</a> ·
  <a href="README.md">简体中文</a>
</p>

---

Firmware for a two-wheel differential-drive base. The STM32 receives wheel targets over USART2 and adjusts each PWM output using encoder feedback. The matching [ROS 2 base node](https://github.com/kevintjq/slam_car/tree/main/src/control_car) lives in slam_car.

![Differential drive · Encoder feedback · Closed-loop speed control with FreeRTOS](docs/architecture-en.svg)

## Overview

| Component | Implementation |
| --- | --- |
| Command input | USART2 interrupts receive one byte at a time and decode direction and speed for each wheel |
| Encoders | TIM1 / TIM2 count pulses for filtered speed estimates and wheel travel |
| Speed control | Incremental PI with `Kp = 0.5`, `Ki = 0.05` and `Kd = 0` |
| Motor output | TIM3 channels 3 and 4 generate PWM. GPIO pins set direction. |

The FreeRTOS tick rate is 1 kHz. Encoder, speed control and motor tasks each delay for 20 ticks (20 ms) per iteration. Execution and scheduling add to the actual period.

## Getting started

```bash
git clone https://github.com/kevintjq/stm32f103c8t6_car.git
cd stm32f103c8t6_car
```

Open [stm32f103c8t6_car.ioc](stm32f103c8t6_car.ioc) in STM32CubeMX to inspect the peripherals. The configuration records CubeMX 6.12.0, STM32Cube FW_F1 V1.8.5 and MDK-ARM V5.32.

**The clone lacks a ready-to-open Keil project.** The `MDK-ARM` Git reference has no submodule URL. Restore the original project or regenerate in a separate copy and reconcile the custom drivers, FreeRTOS configuration and encoder callback. Replacing the HAL driver can erase the counting logic.

## Serial protocol

USART2 uses **115200 baud, 8N1**. Send eight consecutive ASCII digits per frame without separators. The first four control the left wheel and the last four control the right. Each group contains two direction digits (`01` forward, `02` reverse, otherwise zero target) and two speed digits (`00`–`99`).

| Frame | Left target | Right target |
| --- | --- | --- |
| `01100110` | Forward 10 | Forward 10 |
| `02050105` | Reverse 05 | Forward 05 |
| `00000000` | Zero | Zero |

Firmware compensates for right-wheel polarity. Calibrate the speed values on the actual base before interpreting them as m/s or RPM.

## Repository layout

| Path | Purpose |
| --- | --- |
| [`main.c`](Core/Src/main.c) | Peripheral initialization and task creation |
| [`ball.c`](Drivers/Car/ball.c) | Serial interrupt and frame decoder |
| [`encoder.c`](Drivers/Car/encoder.c) | Speed filtering and wheel travel |
| [`pid.c`](Drivers/Car/pid.c) | Wheel speed controller |
| [`Motor.c`](Drivers/Car/Motor.c) | PWM limits and direction control |
| [`stm32f1xx_hal_tim.c`](Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c) | Contains the custom encoder callback |
| [`FreeRTOS/`](FreeRTOS/) | Kernel and scheduler configuration |
| [`docs/`](docs/) | Chinese and English diagrams |

## Limitations

- **Link loss** · The firmware has no independent command timeout. The last speed targets may persist after disconnection. A zero target cannot replace an independent emergency stop.
- **Frame alignment** · A non-digit clears a partial frame. There is no checksum, and a lost digit can misalign subsequent frames.
- **Hardware and licensing** · No wiring diagram is included. Cross-check [main.h](Core/Inc/main.h), peripheral settings and the PCB. Third-party components retain their own licenses. There is no repository-wide license.
