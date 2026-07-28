# 开发者阅读指南：快速理解这个 FOC 项目

这份仓库是一个基于 STM32G431 的 FOC 电机控制项目，核心目标是把“硬件驱动、控制算法、任务调度、通信接口、参数存储”组织成一套可读、可扩展的结构。

如果你现在的目标是“快速读懂源码”，建议不要一上来就从每个文件逐个啃，而是先沿着“启动 -> 任务 -> 控制算法 -> 硬件适配”的顺序看。

---

## 1. 项目定位

这个工程可以分成 4 层：

1. 硬件抽象层
   - 负责和 STM32 外设、编码器、电流采样、MOSFET 驱动桥接。
   - 目录：BSP/

2. 控制算法层
   - 负责 FOC 的电流环、速度环、角度环、校准逻辑。
   - 目录：UserLib/FOC/、UserLib/QD4310/、UserLib/PID/

3. 任务与接口层
   - 负责 FreeRTOS 任务、CAN/UART/PWM 指令、Shell 调试入口。
   - 目录：Applications/

4. 系统初始化层
   - 负责 MCU 初始化、时钟、GPIO、ADC、TIM、SPI、USB 等底层配置。
   - 目录：Core/

---

## 2. 推荐阅读顺序

### 第一阶段：先看工程是怎么启动的

1. [readme.md](../readme.md)
   - 先看项目简介、定位和功能范围。

2. [Core/Src/main.c](../Core/Src/main.c)
   - 这是整个系统的入口。
   - 重点看：HAL_Init()、SystemClock_Config()、MX_FREERTOS_Init()。

3. [Core/Src/app_freertos.c](../Core/Src/app_freertos.c)
   - 这里定义了 4 个任务：DebugTask、FOCTask、CommunicateTask、StartShell。
   - 重点看 FreeRTOS 线程创建和优先级配置。

### 第二阶段：看主控制任务是怎么跑起来的

4. [Applications/Src/FOCTask.cpp](../Applications/Src/FOCTask.cpp)
   - 这是整个 FOC 控制核心任务。
   - 重点看：StartFOCTask()、HAL_ADCEx_InjectedConvCpltCallback()、HAL_TIM_PeriodElapsedCallback()。
   - 这里完成了“电流采样 -> 控制循环 -> PWM 输出”的闭环流程。

5. [Applications/Src/CommunicateTask.cpp](../Applications/Src/CommunicateTask.cpp)
   - 这里负责接收 CAN/UART/PWM 指令并转发给控制器。
   - 重点看命令类型枚举、CAN/UART 回调、状态反馈报文。

6. [Applications/Shell/StartShell.cpp](../Applications/Shell/StartShell.cpp)
   - 这是 Shell 调试入口，便于在系统运行时观察和调试。

### 第三阶段：看控制算法核心

7. [UserLib/FOC/FOC.h](../UserLib/FOC/FOC.h)
   - 定义了 FOC 的核心抽象接口和内部状态变量。
   - 重点看：CtrlType、PID 变量、角度/速度/电流状态变量。

8. [UserLib/FOC/FOC.cpp](../UserLib/FOC/FOC.cpp)
   - 这是 FOC 核心逻辑的实现文件。
   - 重点看：
     - init()/enable()/disable()/start()/stop()
     - calibrate()
     - UpdateCurrent()
     - SetPhaseVoltage()
     - Ctrl()/Ctrl_ISR()/loopCtrl()

9. [UserLib/QD4310/QD4310.h](../UserLib/QD4310/QD4310.h)
   - 这是该项目对 FOC 的封装，专门面向 QD4310 电机。

10. [UserLib/QD4310/QD4310.cpp](../UserLib/QD4310/QD4310.cpp)
   - 这里负责和 Flash 存储、零点校准、UART 波特率、ID 设置等业务逻辑关联。
   - 重点看：load_storage_calibration()、freeze_storage_calibration()。

11. [UserLib/PID/PID.h](../UserLib/PID/PID.h)
   - 这是 PID 库的实现。
   - 重点看增量式/位置式 PID 的实现方式。

### 第四阶段：看硬件适配层

12. [BSP/BLDC_Driver_DRV8300.h](../BSP/BLDC_Driver_DRV8300.h)
   - 三相桥驱动器封装。

13. [BSP/Encoder_MT6826S.h](../BSP/Encoder_MT6826S.h)
   - 编码器驱动封装，负责读取角度。

14. [BSP/CurrentSensor_Embed.h](../BSP/CurrentSensor_Embed.h)
   - 电流采样驱动封装，负责把 ADC 数据换算为相电流。

15. [UserLib/FOC/base_classes/BLDC_Driver.h](../UserLib/FOC/base_classes/BLDC_Driver.h)
   - BLDC 驱动抽象接口。

16. [UserLib/FOC/base_classes/Encoder.h](../UserLib/FOC/base_classes/Encoder.h)
   - 编码器抽象接口。

17. [UserLib/FOC/base_classes/CurrentSensor.h](../UserLib/FOC/base_classes/CurrentSensor.h)
   - 电流传感器抽象接口。

---

## 3. 这套工程最关键的控制链路

你可以把整个项目理解为下面这条链路：

1. ADC 采样当前相电流
2. 当前传感器更新电流值
3. FOC 内部做 Clarke/Park 变换，得到 Id/Iq
4. 用 PID 完成电流环控制
5. 再用速度环和角度环生成目标电流/电压
6. 通过 BLDC 驱动输出 PWM，驱动电机
7. 编码器反馈角度，形成闭环

可以把它概括成：

采样 -> 观测 -> 计算 -> 输出 -> 反馈

---

## 4. 重点函数一览

如果你只是想“先抓主脉络”，建议先看这些函数：

- [Applications/Src/FOCTask.cpp](../Applications/Src/FOCTask.cpp)
  - StartFOCTask()
  - HAL_ADCEx_InjectedConvCpltCallback()
  - HAL_TIM_PeriodElapsedCallback()

- [UserLib/FOC/FOC.cpp](../UserLib/FOC/FOC.cpp)
  - init()
  - enable()
  - calibrate()
  - Ctrl()
  - Ctrl_ISR()
  - loopCtrl()

- [UserLib/QD4310/QD4310.cpp](../UserLib/QD4310/QD4310.cpp)
  - init()
  - load_storage_calibration()
  - freeze_storage_calibration()

- [Applications/Src/CommunicateTask.cpp](../Applications/Src/CommunicateTask.cpp)
  - StartCommunicateTask()
  - HAL_FDCAN_RxFifo0Callback()
  - HAL_UARTEx_RxEventCallback()

---

## 5. 你可以这样阅读

### 如果你想看“系统启动”
- 先看 [Core/Src/main.c](../Core/Src/main.c)
- 再看 [Core/Src/app_freertos.c](../Core/Src/app_freertos.c)

### 如果你想看“FOC 控制核心”
- 先看 [UserLib/FOC/FOC.h](../UserLib/FOC/FOC.h)
- 再看 [UserLib/FOC/FOC.cpp](../UserLib/FOC/FOC.cpp)
- 最后看 [UserLib/QD4310/QD4310.cpp](../UserLib/QD4310/QD4310.cpp)

### 如果你想看“外部如何控制电机”
- 看 [Applications/Src/CommunicateTask.cpp](../Applications/Src/CommunicateTask.cpp)

### 如果你想看“硬件如何接上控制算法”
- 看 [BSP/BLDC_Driver_DRV8300.h](../BSP/BLDC_Driver_DRV8300.h)
- 看 [BSP/Encoder_MT6826S.h](../BSP/Encoder_MT6826S.h)
- 看 [BSP/CurrentSensor_Embed.h](../BSP/CurrentSensor_Embed.h)

---

## 6. 建议的阅读路线

如果你希望在最短时间内建立整体认知，建议按这个顺序：

1. [Core/Src/main.c](../Core/Src/main.c)
2. [Core/Src/app_freertos.c](../Core/Src/app_freertos.c)
3. [Applications/Src/FOCTask.cpp](../Applications/Src/FOCTask.cpp)
4. [UserLib/FOC/FOC.cpp](../UserLib/FOC/FOC.cpp)
5. [UserLib/QD4310/QD4310.cpp](../UserLib/QD4310/QD4310.cpp)
6. [Applications/Src/CommunicateTask.cpp](../Applications/Src/CommunicateTask.cpp)
7. [BSP/BLDC_Driver_DRV8300.h](../BSP/BLDC_Driver_DRV8300.h)
8. [BSP/Encoder_MT6826S.h](../BSP/Encoder_MT6826S.h)
9. [BSP/CurrentSensor_Embed.h](../BSP/CurrentSensor_Embed.h)

如果你愿意，我下一步可以继续帮你把这个项目再往下细化成“按模块拆分的源码阅读清单”，例如把每个模块的职责、入口函数、关键变量都单独列出来。