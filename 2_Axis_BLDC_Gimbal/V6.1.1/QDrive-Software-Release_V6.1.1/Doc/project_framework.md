# 项目框架说明

这份文档把这个 FOC 项目的整体框架、目录结构、模块职责和主要执行链路整理成一份可以直接阅读的说明。你可以把它当成“项目地图”。

---

## 1. 项目定位

这个仓库是一个基于 STM32G431 的高性能 FOC 电机控制项目，整体上可以按下面的职责来理解：

- Applications：应用层，负责任务调度、业务逻辑编排和上层控制流程。
- UserLib：硬件逻辑层，包含 FOC 控制算法、PID、QD4310 项目封装等与电机控制相关的逻辑。
- BSP：硬件适配层，把 UserLib 里的硬件相关逻辑封装成统一接口，供应用层调用。
- Core：STM32CubeMX 自动生成的底层初始化代码，负责 MCU 时钟、GPIO、ADC、PWM、SPI、UART 等硬件初始化。
- USB_Device：也是 STM32CubeMX 生成的 USB CDC 底层初始化与驱动层代码，主要负责 USB 物理传输和协议底层。
- ShellPlugs：属于 Application 侧的业务逻辑入口，定义了 Shell/CDC 相关的命令处理和交互逻辑。

也就是说，这个项目不是把所有内容都混在一起，而是把“调度、控制逻辑、硬件封装、底层初始化”分成了不同层次。 

> 你对这个项目的理解是对的：Application 负责任务调度；UserLib 负责硬件逻辑；BSP 把这些逻辑封装成统一接口；Core 和 USB_Device 则主要是底层初始化与驱动支撑，业务逻辑不应该放在它们内部。

---

## 2. 代码归属：哪些是自动生成，哪些是手写

这个项目最容易混淆的地方，就是“哪些文件是 CubeMX/STM32 自动生成的，哪些文件是项目自己维护的”。

### 2.1 自动生成的内容

这类文件通常属于底层初始化和驱动框架，主要负责让 MCU 的硬件能跑起来，不包含电机控制业务逻辑。

- Core 目录
  - [Core/Src/main.c](../Core/Src/main.c)
  - [Core/Src/gpio.c](../Core/Src/gpio.c)
  - [Core/Src/adc.c](../Core/Src/adc.c)
  - [Core/Src/dma.c](../Core/Src/dma.c)
  - [Core/Src/fdcan.c](../Core/Src/fdcan.c)
  - [Core/Src/spi.c](../Core/Src/spi.c)
  - [Core/Src/tim.c](../Core/Src/tim.c)
  - [Core/Src/usart.c](../Core/Src/usart.c)
  - [Core/Src/stm32g4xx_it.c](../Core/Src/stm32g4xx_it.c)
  - [Core/Inc/*.h](../Core/Inc)

- USB_Device 目录
  - [USB_Device/App/usb_device.c](../USB_Device/App/usb_device.c)
  - [USB_Device/App/usbd_cdc_if.c](../USB_Device/App/usbd_cdc_if.c)
  - [USB_Device/App/usbd_desc.c](../USB_Device/App/usbd_desc.c)
  - [USB_Device/Target/usbd_conf.c](../USB_Device/Target/usbd_conf.c)
  - 对应的 .h 头文件

这些文件的定位是：
- 初始化硬件寄存器
- 配置中断和 DMA
- 提供 USB CDC 的底层传输通道

它们本身不是“业务逻辑代码”，而是“运行环境代码”。

### 2.2 手写/项目自维护的内容

这类文件属于项目真正的业务和控制代码。

- Applications 目录
  - [Applications/Src/FOCTask.cpp](../Applications/Src/FOCTask.cpp)
  - [Applications/Src/CommunicateTask.cpp](../Applications/Src/CommunicateTask.cpp)
  - [Applications/Src/DebugTask.cpp](../Applications/Src/DebugTask.cpp)
  - [Applications/Shell/StartShell.cpp](../Applications/Shell/StartShell.cpp)
  - [Applications/Shell/ShellPlugs.cpp](../Applications/Shell/ShellPlugs.cpp)

  这里面放的是任务调度、Shell 业务、通信业务、控制任务编排。

- UserLib 目录
  - [UserLib/FOC/FOC.cpp](../UserLib/FOC/FOC.cpp)
  - [UserLib/QD4310/QD4310.cpp](../UserLib/QD4310/QD4310.cpp)
  - [UserLib/PID/PID.h](../UserLib/PID/PID.h)

  这里面放的是真正的 FOC 控制逻辑和项目级封装。

- BSP 目录
  - [BSP/BLDC_Driver_DRV8300.h](../BSP/BLDC_Driver_DRV8300.h)
  - [BSP/Encoder_MT6826S.h](../BSP/Encoder_MT6826S.h)
  - [BSP/CurrentSensor_Embed.h](../BSP/CurrentSensor_Embed.h)
  - [BSP/Storage_EmbeddedFlash.cpp](../BSP/Storage_EmbeddedFlash.cpp)

  这里面是“硬件抽象层”，把底层细节封装成统一接口。

### 2.3 需要特别注意的一点

即使某些文件位于 Core 或 USB_Device 目录下，也不一定意味着它们“只能看一眼就没用了”。

例如：
- [Core/Src/app_freertos.c](../Core/Src/app_freertos.c) 里虽然是生成式框架文件，但它实际承担了“创建任务”的职责。
- [Core/Src/main.c](../Core/Src/main.c) 里虽然是启动入口，但它仍然是整个系统的总入口。

所以，读代码时不要只看目录名，而要看它到底在做什么。

### 2.4 你可以这样判断文件的定位

- 看目录名：
  - Core -> 底层初始化
  - USB_Device -> USB 底层驱动
  - Applications -> 任务和业务逻辑
  - UserLib -> 控制算法和项目逻辑
  - BSP -> 硬件适配封装

- 看代码内容：
  - 如果是 HAL 初始化、GPIO、DMA、中断配置 -> 属于底层初始化
  - 如果是任务创建、命令处理、Shell 回调 -> 属于应用层
  - 如果是 FOC、PID、校准、控制模式 -> 属于控制逻辑
  - 如果是 PWM、SPI、ADC 封装 -> 属于 BSP 硬件适配

### 2.5 关于 USB CDC 的定位

这里最好单独说清楚：

- [USB_Device/App/usbd_cdc_if.c](../USB_Device/App/usbd_cdc_if.c) 这类文件负责“USB CDC 传输通道”的底层实现。
- 但真正的“业务逻辑”比如命令解析、Shell 注册、用户交互，应该在 [Applications/Shell/ShellPlugs.cpp](../Applications/Shell/ShellPlugs.cpp) 这类 Application 代码中实现。

所以可以把它理解成：

- USB_Device：负责“把数据送进来/送出去”
- Applications：负责“收到数据后怎么处理”

---

## 3. 项目目录结构

```text
QDrive-Software-Release_V6.1.1/
├── Applications/
│   ├── Inc/
│   │   └── task_public.h
│   ├── Shell/
│   │   ├── ShellPlugs.cpp
│   │   └── StartShell.cpp
│   └── Src/
│       ├── CommunicateTask.cpp
│       ├── DebugTask.cpp
│       └── FOCTask.cpp
├── BSP/
│   ├── BLDC_Driver_DRV8300.h
│   ├── CurrentSensor_Embed.h
│   ├── Encoder_MT6826S.h
│   ├── Storage_EmbeddedFlash.cpp
│   ├── Storage_EmbeddedFlash.h
│   └── sys_public.h
├── Core/
│   ├── Inc/
│   └── Src/
│       ├── app_freertos.c
│       ├── main.c
│       └── ...
├── Doc/
│   ├── for_developer.md
│   ├── for_user.md
│   └── Images/
├── UserLib/
│   ├── FOC/
│   │   ├── base_classes/
│   │   ├── FOC.cpp
│   │   ├── FOC.h
│   │   └── readme.md
│   ├── LetterShell/
│   ├── PID/
│   └── QD4310/
│       ├── QD4310.cpp
│       └── QD4310.h
├── CMakeLists.txt
├── CMakePresets.json
├── FOC_QD4310.ioc
├── readme.md
└── ...
```

---

## 4. 分层架构图

```mermaid
flowchart TD
    A[应用层: DebugTask / StartShell / CommunicateTask / FOCTask] --> B[任务层: FreeRTOS Tasks]
    B --> C[控制层: FOC / QD4310 / PID]
    C --> D[硬件抽象层: Driver / Encoder / CurrentSensor / Storage]
    D --> E[底层驱动层: STM32 HAL / ADC / PWM / SPI / CAN / UART]
```

---

## 5. 模块职责一览

| 层 | 目录/文件 | 职责 |
|---|---|---|
| 系统入口 | [Core/Src/main.c](../Core/Src/main.c) | 程序入口，完成 MCU 初始化、时钟配置、外设初始化、FreeRTOS 启动 |
| 任务管理 | [Core/Src/app_freertos.c](../Core/Src/app_freertos.c) | 创建并调度 DebugTask、FOCTask、CommunicateTask、StartShell |
| Debug 任务 | [Applications/Src/DebugTask.cpp](../Applications/Src/DebugTask.cpp) | 作为系统调试/占位任务，当前主要用于保活和后续扩展 |
| FOC 主任务 | [Applications/Src/FOCTask.cpp](../Applications/Src/FOCTask.cpp) | 负责启动控制任务、采样电流、触发控制中断、调用 FOC 控制循环 |
| 通信任务 | [Applications/Src/CommunicateTask.cpp](../Applications/Src/CommunicateTask.cpp) | 处理 CAN/UART/PWM 命令，向控制器发送控制命令并回传状态 |
| Shell 入口 | [Applications/Shell/StartShell.cpp](../Applications/Shell/StartShell.cpp) | 初始化 Shell 调试环境，提供交互式调试入口 |
| Shell/CDC 业务逻辑 | [Applications/Shell/ShellPlugs.cpp](../Applications/Shell/ShellPlugs.cpp) | 定义 Shell 与 CDC 相关的业务逻辑，例如命令注册、回调处理和交互入口 |
| FOC 核心 | [UserLib/FOC/FOC.h](../UserLib/FOC/FOC.h)、[UserLib/FOC/FOC.cpp](../UserLib/FOC/FOC.cpp) | 实现 Clarke/Park 变换、当前环、速度环、角度环、校准逻辑 |
| QD4310 封装 | [UserLib/QD4310/QD4310.h](../UserLib/QD4310/QD4310.h)、[UserLib/QD4310/QD4310.cpp](../UserLib/QD4310/QD4310.cpp) | 对 FOC 做一层项目专用封装，负责存储、零点、ID、波特率等业务逻辑 |
| PID | [UserLib/PID/PID.h](../UserLib/PID/PID.h) | 提供位置式与增量式 PID 实现 |
| 三相驱动 | [BSP/BLDC_Driver_DRV8300.h](../BSP/BLDC_Driver_DRV8300.h) | 把三相 MOSFET 驱动桥封装成统一接口 |
| 编码器 | [BSP/Encoder_MT6826S.h](../BSP/Encoder_MT6826S.h) | 读取编码器角度数据 |
| 电流采样 | [BSP/CurrentSensor_Embed.h](../BSP/CurrentSensor_Embed.h) | 通过 ADC 采样并换算成相电流 |
| 存储 | [BSP/Storage_EmbeddedFlash.h](../BSP/Storage_EmbeddedFlash.h) | 保存校准结果和运行参数 |
| 工程构建 | [CMakeLists.txt](../CMakeLists.txt) | 定义编译目标、依赖库和生成固件文件 |

---

## 6. 任务与职责边界

### 6.1 Applications 负责什么

Applications 主要负责“调度和业务组织”，它不直接处理底层寄存器，也不负责具体电机算法实现，而是负责：

- 组织 FreeRTOS 任务
- 调用控制任务和通信任务
- 处理 Shell/CDC 业务逻辑
- 把外部命令转成对 FOC 控制层的调用

### 6.2 UserLib 负责什么

UserLib 负责“控制逻辑”，它是项目内真正与电机控制相关的核心代码：

- FOC 控制算法
- PID 控制器
- QD4310 的项目级封装
- 电机参数校准与存储逻辑

### 6.3 BSP 负责什么

BSP 是“硬件适配层”，作用是把具体硬件访问封装成统一接口：

- BLDC 驱动接口
- 编码器接口
- 电流采样接口
- 存储接口

这样 Application 和 UserLib 不需要直接依赖某个具体外设细节。

### 6.4 Core / USB_Device 负责什么

- Core：由 STM32CubeMX 自动生成，负责底层初始化。
- USB_Device：由 STM32CubeMX 自动生成，负责 USB CDC 的底层驱动与初始化。

它们负责的是“设备如何工作”，而不是“业务功能如何组织”。

### 6.5 ShellPlugs 的定位

[Applications/Shell/ShellPlugs.cpp](../Applications/Shell/ShellPlugs.cpp) 中定义的内容，属于 Application 侧的业务逻辑，而不是底层 USB 驱动层。也就是说：

- USB_Device 负责传输通道
- ShellPlugs 负责命令和业务处理

这两者之间是“底层传输”和“上层业务”关系。

---

## 7. 运行时执行流程

```mermaid
flowchart LR
    A[main] --> B[HAL 初始化]
    B --> C[FreeRTOS 启动]
    C --> D[创建 DebugTask]
    C --> E[创建 FOCTask]
    C --> F[创建 CommunicateTask]
    C --> G[创建 StartShell]
    E --> H[FOCTask 启动 FOC]
    H --> I[ADC 采样电流]
    I --> J[FOC loopCtrl]
    J --> K[PID 控制输出]
    K --> L[BLDC 驱动输出 PWM]
    L --> M[编码器反馈角度]
    M --> J
    F --> N[接收 CAN/UART/PWM 指令]
    N --> O[下发控制命令]
    O --> J
    G --> P[初始化 Shell 调试环境]
```

---

## 8. 关键调用链说明

### 6.1 启动链路

1. [Core/Src/main.c](../Core/Src/main.c) 先完成硬件初始化。
2. [Core/Src/app_freertos.c](../Core/Src/app_freertos.c) 创建线程。
3. [Applications/Src/FOCTask.cpp](../Applications/Src/FOCTask.cpp) 中的 StartFOCTask() 负责初始化和启动 FOC。
4. [Applications/Src/CommunicateTask.cpp](../Applications/Src/CommunicateTask.cpp) 负责接收外部控制指令。

### 6.2 控制链路

1. [Applications/Src/FOCTask.cpp](../Applications/Src/FOCTask.cpp) 中的 ADC 回调函数触发电流更新。
2. [UserLib/FOC/FOC.cpp](../UserLib/FOC/FOC.cpp) 中的 UpdateCurrent() 根据采样值计算 Id/Iq。
3. PID 控制器根据目标值与反馈值生成控制输出。
4. 输出通过 [BSP/BLDC_Driver_DRV8300.h](../BSP/BLDC_Driver_DRV8300.h) 变成 PWM，占空比驱动三相桥。
5. [BSP/Encoder_MT6826S.h](../BSP/Encoder_MT6826S.h) 提供角度反馈，形成闭环。

### 6.3 参数与存储链路

1. [UserLib/QD4310/QD4310.cpp](../UserLib/QD4310/QD4310.cpp) 中负责从 Flash 读取校准数据。
2. 校准完成后通过存储模块写回参数，供下次上电恢复。
3. 这部分逻辑使系统可以在掉电后保持校准状态和零点信息。

---

## 9. 适合新手的阅读顺序

如果你是第一次读这个项目，建议按下面顺序阅读：

1. [Core/Src/main.c](../Core/Src/main.c)
2. [Core/Src/app_freertos.c](../Core/Src/app_freertos.c)
3. [Applications/Src/FOCTask.cpp](../Applications/Src/FOCTask.cpp)
4. [UserLib/FOC/FOC.cpp](../UserLib/FOC/FOC.cpp)
5. [UserLib/QD4310/QD4310.cpp](../UserLib/QD4310/QD4310.cpp)
6. [Applications/Src/CommunicateTask.cpp](../Applications/Src/CommunicateTask.cpp)
7. [BSP/BLDC_Driver_DRV8300.h](../BSP/BLDC_Driver_DRV8300.h)
8. [BSP/Encoder_MT6826S.h](../BSP/Encoder_MT6826S.h)
9. [BSP/CurrentSensor_Embed.h](../BSP/CurrentSensor_Embed.h)

---

## 10. 一句话总结

这个项目可以理解为：

- 任务层负责“让系统跑起来”；
- FOC 层负责“算怎么控”；
- BSP 层负责“把控制信号真正送到硬件上”；
- 通信层负责“外部如何指挥它”。
