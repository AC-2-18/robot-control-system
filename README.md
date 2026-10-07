# Robot Project Repository

这是一个包含多个机器人相关项目的Git仓库，包含STM32 IMU项目、ESP32音频项目和Python机器人控制项目。

## 机体工程更新（2026-10-07）

本次只更新 `stm32-imu-project/`：同步最新轮腿机体控制源码，补齐 Keil 工程文件，新增转向/侧倾、X 键复位、提起落地恢复等更新说明。ESP32、网页控制端及原有文档目录保持不变。

查看 [STM32 工程入口](stm32-imu-project/README.md)、[本次更新说明](stm32-imu-project/outputs/STM32机体更新说明_2026-10-07.md)及[修改与问题记录](stm32-imu-project/outputs/修改与问题记录.md)。已完成软件编译、链接和状态机测试；触地误判问题仍待解决，未进行本次实机测试。

## 项目结构

```
robot-project/
├── stm32-imu-project/          # STM32 H7 IMU项目
│   ├── Core/                   # 核心代码
│   ├── Drivers/               # 驱动程序
│   ├── User/                  # 用户应用代码
│   └── README.md
├── esp32-audio-project/        # ESP32音频项目
│   ├── src/                   # 源代码
│   ├── mp3_data/              # 音频文件
│   ├── static/                # 静态资源
│   └── README.md
├── robot-control/             # 机器人控制项目
│   ├── main.py                # 主程序
│   ├── requirements.txt       # 依赖
│   ├── model/                 # 语音模型
│   └── README.md
├── docs/                      # 文档文件
│   ├── 流程图.png
│   ├── 目标点.xlsx
│   ├── 实际参数.docx
│   └── 问题.docx
├── .gitignore                 # 忽略文件配置
└── README.md                  # 项目总说明
```

## 项目说明

### 1. STM32 IMU项目
- 基于STM32H7的惯性测量单元项目
- 包含BMI088传感器驱动
- 支持CAN总线通信
- 使用FreeRTOS实时操作系统
- 实现卡尔曼滤波和Mahony滤波算法

### 2. ESP32音频项目
- 基于ESP32的音频播放和语音识别系统
- 支持MP3/WAV音频播放
- 集成Vosk离线语音识别
- 使用WebSocket进行实时通信
- 基于FastAPI的后端服务

### 3. 机器人控制项目
- 基于Python的机器人控制平台
- Web界面控制
- 语音识别集成
- 音频播放功能
- 实时通信控制

## 使用说明

1. 克隆仓库：`git clone https://github.com/AC-2-18/robot-control-system.git`
2. 根据各个项目的README安装依赖
3. 编译和运行各个项目

## 贡献

欢迎提交Issue和Pull Request来改进这个项目。

## 许可证

请参考各个项目的具体许可证信息。
