# 轮腿自平衡机器人 STM32 机体工程

本目录包含 STM32H723ZG 双轮腿机器人的机体控制工程：BMI088 姿态解算、VMC/LQR 平衡控制、PS2 遥控、FDCAN 电机驱动与 UART7 里程计输出。

**最近更新：2026-10-07。** 已同步最新机体源码，补齐 Keil 工程入口。ESP32 和网页端保持原版本。

- [本次更新说明：变化、参数、验证与已知问题](outputs/STM32机体更新说明_2026-10-07.md)
- [修改历史与问题记录](outputs/修改与问题记录.md)

## 编译入口

打开 `MDK-ARM/CtrlBoard-H7_IMU.uvprojx`，选择 `CtrlBoard-H7_IMU` 并执行 Rebuild。当前工程使用 ARM Compiler 5.06 update 7、STM32H7xx_DFP 3.1.1 与 CMSIS 5.8.0；详见更新说明。

| 目录/文件 | 用途 |
|---|---|
| `Core/` | CubeMX 生成的初始化、HAL 接口、FreeRTOS 任务入口 |
| `User/APP/` | INS、左右底盘、速度观测、PS2、里程计任务 |
| `User/Algorithm/` | VMC、LQR 增益计算、PID、Mahony、滤波算法 |
| `User/Devices/` / `User/Bsp/` | BMI088、电机驱动与板级支持 |
| `Drivers/` / `Middlewares/` | HAL、CMSIS/DSP、FreeRTOS |
| `MDK-ARM/` | Keil 工程与 STM32H723 启动汇编 |
| `CtrlBoard-H7_IMU.ioc` | CubeMX 外设与时钟配置 |
| `outputs/` | 版本更新说明及修改/问题记录 |

## 当前功能与限制

支持行进同时转向、自动侧倾、X 键停机重启，以及提起后对 yaw/位置/速度反馈的等待与渐进恢复。当前源码已完成本次全量编译、链接与落地状态机软件测试，未做本次烧录或实机测试。

**触地判断仍有已登记的误判问题（BUG-006）。** 落地等待期间仍保留部分平衡和腿部输出；该功能不代表空中全部电机断动力。具体行为、参数与待验证事项请先阅读更新说明。

## 硬件与通信

主控 STM32H723ZG，BMI088 使用 SPI2；右侧电机 FDCAN1、左侧电机 FDCAN2，关节 DM4310、轮毂 DM6215；PS2 使用 GPIO 模拟 SPI；UART7 向 ESP32 输出里程计。当前 UART 帧与结构体布局保持旧版兼容。

源文件包含历史 GBK 与 UTF-8 编码，阅读中文注释时请使用对应编码。个人 IDE 配置、调试日志和编译产物不纳入版本管理。
