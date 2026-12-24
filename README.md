
<h1 align="center">STM32F103C8T6 Car</h1>

<p align="center">基于 STM32F103C8T6 与 FreeRTOS 的差速小车固件</p>

<p align="center">
  <a href="#项目概览">项目概览</a> ·
  <a href="#快速开始">快速开始</a> ·
  <a href="#串口控制协议">串口控制协议</a> ·
  <a href="#工程结构">工程结构</a> ·
  <a href="#已知限制">已知限制</a>
</p>

---

本仓库包含一套 STM32F103C8T6 小车固件工程：使用 FreeRTOS 调度编码器、PID、电机、串口接收和指示灯任务，通过 USART2 接收固定长度的差速轮控制帧。

## 项目概览

| 项目 | 当前配置 |
| --- | --- |
| MCU | STM32F103C8T6 |
| RTOS | FreeRTOS |
| STM32CubeMX | 6.12.0 配置文件 |
| STM32 固件包 | STM32Cube FW_F1 V1.8.5 |
| `.ioc` 目标工具链 | MDK-ARM V5.32 |
| 控制输入 | USART2，115200 baud，8-N-1 |
| 电机反馈 | TIM1/TIM2 编码器接口，代码内含速度与里程计算 |
| 电机控制 | PWM 与方向 GPIO；原工程说明使用 TB6612 驱动 |

仓库没有包含接线图或经验证的通用引脚说明。请按 `main.h`、`.ioc` 和实际 PCB/驱动板核对连接，不要只凭模块名称接线。

## 快速开始

### 获取代码

```bash
git clone https://github.com/kevintjq/stm32f103c8t6_car.git
cd stm32f103c8t6_car
```

### 工程文件与工具链

根目录的 `stm32f103c8t6_car.ioc` 是 STM32CubeMX 配置来源。配置记录的 CubeMX 版本为 6.12.0、STM32Cube FW_F1 版本为 1.8.5，目标工具链为 MDK-ARM V5.32。

**Keil 工程目前不能通过普通克隆完整取得。** `MDK-ARM` 在 Git 中是一个 submodule 指针，但仓库没有 `.gitmodules`，原子仓库 URL 也暂不可用。克隆后该目录为空；即使使用 `git clone --recurse-submodules`，Git 也没有 URL 可供下载。仓库源码和 `.ioc` 仍可查看，但当前仓库没有可直接打开的 Keil 工程文件。

如果之后找回 submodule 原地址，需要先补充 `.gitmodules`，再初始化 submodule。否则可在 STM32CubeMX 中打开 `.ioc` 并自行生成适合本机工具链的工程。重新生成前请备份工作区，并检查生成器对已有 `Core` 文件的处理方式。

### 编译与下载

仓库当前没有可验证的根目录构建脚本，也没有已检出的 Keil 工程，因此这里不提供未经验证的编译命令。恢复 `MDK-ARM` 工程后，使用其匹配的 MDK-ARM 工具链构建，并按实际板卡选择下载器和目标芯片。

首次上电或测试电机前，请先让车轮离地，使用低速指令验证方向、PWM 和急停行为。

## 串口控制协议

固件在 USART2 上以中断方式接收 ASCII 数字。每帧固定为 **8 个数字字符**，不需要分隔符：

| 字段 | 长度 | 含义 |
| --- | --- | --- |
| 左轮方向 | 2 位 | `01` 正向，`02` 反向，其他值停止 |
| 左轮速度 | 2 位 | `00` 至 `99` |
| 右轮方向 | 2 位 | `01` 正向，`02` 反向，其他值停止 |
| 右轮速度 | 2 位 | `00` 至 `99` |

示例：

```text
01100110  左轮正向、数值 10；右轮正向、数值 10
01050200  左轮正向、数值 05；右轮停止
00000000  两轮停止
```

速度字段是固件传给控制任务的数值，不应直接当作 m/s 或 RPM。实际速度与编码器标定、电机、减速比和供电有关。右轮在实现中有方向符号补偿；如果实车方向与预期不符，应先核对电机接线和安装方向。

接收器只把数字字符累积为帧，收到非数字字符会清空当前帧。因此发送端应发送 8 个 ASCII 数字；避免在数字中间插入空格或其他文本。

## 工程结构

| 路径 | 内容 |
| --- | --- |
| `Core/` | STM32 HAL 初始化、主入口、中断与系统文件 |
| `Drivers/Car/` | 电机、编码器、PID、串口输出和控制帧解析 |
| `Drivers/CMSIS/` | CMSIS 头文件和设备支持文件 |
| `Drivers/STM32F1xx_HAL_Driver/` | STM32F1 HAL/LL 驱动 |
| `FreeRTOS/` | FreeRTOS 内核与配置 |
| `Middlewares/` | USB Device 与 FatFs 组件 |
| `USB_DEVICE/`、`FATFS/` | USB MSC 与文件系统应用配置 |
| `MDK-ARM` | 未解析的 Git submodule 指针；克隆时为空 |
| `stm32f103c8t6_car.ioc` | STM32CubeMX 外设与工具链配置 |

## 已知限制

- submodule URL 缺失，现成 Keil 工程无法随仓库克隆。
- README 中的硬件组成是项目目标说明，不是接线图或板级认证；请对照具体电机驱动板和 PCB。
- 仓库根目录没有统一 `LICENSE` 文件。STM32、CMSIS、FreeRTOS、USB 和 FatFs 等第三方组件的许可声明应以各自随附文件为准；不要把单个第三方组件的许可证自动视为整个仓库的许可证。
- 本次整理只调整文档、Git 忽略规则和目录位置，不修改固件源码。
