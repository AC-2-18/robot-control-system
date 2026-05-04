# STM32 H7 IMU Project

这是一个基于STM32H7的惯性测量单元(IMU)项目，主要用于机器人姿态检测和运动控制。

## 项目概述

- **处理器**: STM32H7系列
- **传感器**: BMI088 (加速度计和陀螺仪)
- **通信**: FDCAN总线
- **操作系统**: FreeRTOS
- **滤波算法**: 卡尔曼滤波和Mahony滤波

## 项目结构

```
stm32-imu-project/
├── Core/                   # 核心代码
│   ├── Inc/               # 头文件
│   └── Src/               # 源文件
├── Drivers/               # 驱动程序
│   ├── CMSIS/             # CMSIS核心库
│   └── STM32H7xx_HAL_Driver/ # STM32 HAL驱动
├── User/                  # 用户应用代码
│   ├── Algorithm/         # 算法实现
│   ├── APP/               # 应用程序
│   ├── Bsp/               # 板级支持包
│   ├── Controller/        # 控制器
│   ├── Devices/           # 设备驱动
│   └── Lib/               # 库文件
└── README.md
```

## 主要功能

1. **传感器初始化**: BMI088传感器初始化和配置
2. **数据采集**: 实时采集加速度和角速度数据
3. **滤波处理**: 使用卡尔曼滤波和Mahony滤波算法处理传感器数据
4. **CAN通信**: 通过FDCAN总线与其他设备通信
5. **实时控制**: 基于FreeRTOS的实时任务调度

## 编译和运行

使用Keil MDK-ARM或其他STM32开发环境编译项目。

## 文件说明

- `main.c`: 主程序入口
- `BMI088driver.h/c`: BMI088传感器驱动
- `kalman_filter.h/c`: 卡尔曼滤波实现
- `mahony_filter.h/c`: Mahony滤波实现
- `can_bsp.h/c`: CAN总线实现

## 依赖

- STM32H7 HAL库
- FreeRTOS
- BMI088驱动库
