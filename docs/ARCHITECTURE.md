# ActiveVision — 架构

ActiveVision 是一个让目标保持在画面中央的云台（pan-tilt）摄像头。PC 运行视觉程序；ESP32-S3 单片机驱动两个舵机，并负责所有运动安全限制。

> 本文档状态：V1 设计。标注“（计划）”的部分对应的代码尚未编写。

## 系统概览

```mermaid
flowchart LR
    CAM[USB 摄像头] -->|图像帧| VIS
    subgraph PC [PC: C++17 / OpenCV]
        VIS[Camera] --> TRK[Tracker<br/>HSV 颜色目标]
        TRK -->|像素误差| CTL[Controller<br/>误差 → 绝对角度]
        CTL --> SER[SerialLink]
        TRK --> LOG[CSV 日志]
    end
    SER <-->|USB Serial/JTAG<br/>ASCII 行协议| FW
    subgraph MCU [ESP32-S3: C / ESP-IDF]
        FW[指令解析] --> MOT[运动限制<br/>限幅 + 限速 + 看门狗]
        MOT --> PWM[LEDC 50 Hz PWM]
    end
    PWM --> PAN[水平舵机 Pan]
    PWM --> TILT[垂直舵机 Tilt]
    PSU[5 V 电源] --> PAN
    PSU --> TILT
```

按时序要求划分职责：

| 一侧 | 负责 | 不负责 |
|---|---|---|
| PC | 图像采集、目标检测、控制律、日志、性能测量 | 安全限制（PC 程序随时可能被关闭或断开） |
| ESP32-S3 | PWM 时序、角度限幅、限速、看门狗 | 任何图像处理 |

## 控制环

每一帧：

1. Tracker 返回目标中心 `(x, y)`，或返回“丢失”。
2. 像素误差 `e = x - cx`（`y` 方向同理）。
3. 角度误差 `Δθ = atan(e / fx)`，`fx` 是以像素为单位的焦距；标定前用视场角估算，标定后用标定值。
4. 如果 `|e|` 在死区内，不发送指令。
5. 新的绝对指令 `θ_cmd = θ_prev + k · Δθ`，增益 `0 < k < 1`。
6. 发送 `θ_cmd`；固件回复中带有它实际接受的角度，作为下一帧的 `θ_prev`。
7. 目标连续 N 帧丢失时，PC 停止发送；固件看门狗保持最后的角度。

为什么用绝对角度：相机和处理有 50–150 ms 延迟，相对指令（`+12.8°`）是根据过时的画面算出来的，会累积超调。绝对目标是幂等的，重复发送也没有副作用。

## 串口协议（V1）

ASCII，一行一条指令，以 `\n` 结尾。角度用 0.01° 为单位的整数（centidegree），固件不需要解析浮点数。`seq` 是 PC 选择的 0–65535 计数，固件原样返回。

| 方向 | 格式 | 含义 |
|---|---|---|
| PC → MCU | `A <seq> <pan_cdeg> <tilt_cdeg>` | 两个舵机转到绝对角度 |
| PC → MCU | `L <seq> <0\|1>` | 状态 LED 关/开（用于延迟测量） |
| MCU → PC | `OK <seq> <pan_cdeg> <tilt_cdeg>` | 已接受；返回的是限幅后的值 |
| MCU → PC | `ERR <seq> <code>` | 已拒绝；舵机不动 |

错误码：`1` 格式错误，`2` 未知指令，`3` 行过长。如果连 `seq` 都读不出来，回复中用 `-` 代替（`ERR - 1`）。

传输走 USB，USB 本身会校验每个数据包，所以 V1 不加校验和。如果以后改用裸 UART 引脚，再加上。

唯一的定义来源将是 `common/protocol.h`（计划）；本表必须与它一致。

## 固件安全规则

- 角度在到达 PWM 之前，按每个轴配置的机械范围限幅。
- 限速：输出角度以有限速度向指令角度移动，错误指令不会让机构猛打。
- 看门狗：500 ms 内没有收到合法指令 → 保持当前角度（不归中，归中是一个意外动作）。
- 舵机由独立 5 V 电源供电，与开发板共地；不使用 GPIO 或 3.3 V 引脚供电。

## 仓库结构（计划）

```text
ActiveVision/
├── common/             纯 C，同时编进 MCU 和 PC
│   ├── protocol.h/.c   指令解析与格式化
│   └── motion.h/.c     限幅、限速
├── firmware/           ESP-IDF 工程（把 common/ 作为组件引用）
│   ├── main/
│   └── components/servo/   LEDC 舵机驱动
├── vision/             PC 程序，C++17，CMake + vcpkg
│   ├── src/            camera、tracker、controller、serial_link、logger
│   └── tests/          GoogleTest；同时测试 common/
├── tools/              实验分析脚本
├── experiments/        原始 CSV 日志与结果汇总
├── hardware/           BOM.md、wiring/、3d_models/
└── docs/
```

## 技术决策

### 视觉放在 PC，控制放在 MCU（2026-12-01）
- 背景：系统既要做图像处理，又要精确、安全地控制电机时序。
- 选项：A — PC 视觉 + MCU 控制：完整 OpenCV 加实时控制器，需要一根 USB 线。B — 全部放在 ESP32 上，用 OV2640 摄像头：可独立运行，但内存和算力很少，实际上用不了 OpenCV。C — 树莓派全包：独立 Linux，但 PWM 时序不够稳定，还要额外花钱。
- 决定：A。用的是已有硬件，视觉代码迭代快，固件和上位机之间边界清楚。
- 风险：USB 增加环路延迟；在延迟实验中实测。
- 参考：OpenCV 和业余机器人领域常见的云台追踪设计。

### ESP32-S3 + ESP-IDF，而不是 Arduino 框架或 STM32（2026-12-01）
- 背景：固件要体现嵌入式能力，而不只是一个能跑的 sketch。
- 选项：A — ESP32-S3 + ESP-IDF：官方框架，有 FreeRTOS、直接的外设驱动、原生 USB，开发板便宜。B — ESP32 + Arduino：上手最快，但把外设和 RTOS 都藏起来了。C — STM32 + HAL：工业界认可度高，但环境搭建更难，板子更贵。
- 决定：A。它展示了固件岗位会问到的外设和 RTOS，同时成本和搭建门槛都低。STM32 留作以后的版本。
- 风险：ESP-IDF 有学习曲线；靠官方示例降低难度。
- 参考：ESP-IDF 的 LEDC 和 USB Serial/JTAG 示例；esp-iot-solution 的 servo 组件（Apache-2.0）。

### 使用绝对角度指令（2026-12-01）
- 背景：最初的设想发送相对的 `PAN_DELTA` 指令。
- 选项：A — 相对增量：简单，但过时的画面会累积超调，丢包会造成漂移。B — 绝对角度：幂等，固件可以直接限幅。
- 决定：B。
- 风险：PC 和 MCU 对当前角度的认识不一致；用 `OK` 中回传的角度避免。

### 指令走原生 USB Serial/JTAG 口（2026-12-01）
- 背景：ESP32-S3-DevKitC-1 有两个 USB 口：原生 USB Serial/JTAG 和 USB 转 UART 桥接口。
- 选项：A — 协议走 USB Serial/JTAG，控制台日志走 UART0：一根线同时用于烧录、GDB 的 JTAG 调试和协议通信，日志不会和协议行混在一起。B — 协议和日志都走 UART 桥接口：日志必须关闭或过滤。
- 决定：A。
- 风险：部分第三方开发板没有第二个口，此时退回 B。开发板到货时确认。

### 上位机工具链：CMake + vcpkg、独立版 Asio、GoogleTest（2026-12-01）
- 背景：PC 程序需要 OpenCV、串口库和测试框架，现在在 Windows 上构建，以后也要在 Linux 上构建。
- 串口库选项：A — 独立版 Asio（BSL-1.0）：仅头文件，成熟，跨平台的 `serial_port`。B — libserialport（LGPL-3.0）：小巧的 C API，许可证要求动态链接。C — 自己写 Win32 + POSIX 封装：没有依赖，但要维护两套代码。
- 决定：依赖用 vcpkg manifest 管理；串口用 Asio；测试用 GoogleTest（BSD-3-Clause）。OpenCV 是 Apache-2.0。
- 风险：第一次用 vcpkg 编译 OpenCV 很慢；CI 改用发行版自带的 OpenCV 包。
