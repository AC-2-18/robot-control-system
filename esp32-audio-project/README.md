# ESP32 Audio Project

这是一个基于ESP32的音频播放和语音识别系统，主要用于机器人语音交互。

## 项目概述

- **平台**: ESP32
- **音频处理**: 支持MP3/WAV格式音频播放
- **语音识别**: Vosk离线语音识别
- **通信**: WebSocket实时通信
- **后端**: FastAPI

## 项目结构

```
esp32-audio-project/
├── src/                   # 源代码
│   └── main.cpp           # 主程序
├── mp3_data/              # 音频文件
├── static/                # 静态资源
├── lib/                   # 库文件
│   └── ESP32-audioI2S-master/ # 音频库
└── README.md
```

## 主要功能

1. **音频播放**: 播放MP3和WAV格式的音频文件
2. **语音识别**: 使用Vosk进行离线语音识别
3. **WebSocket通信**: 实时传输音频数据和识别结果
4. **Web界面**: 提供Web控制界面
5. **音频列表管理**: 动态管理可播放的音频文件

## 运行要求

### 硬件要求
- ESP32开发板
- 音频输出模块（如I2S音频模块）

### 软件要求
- PlatformIO
- Python 3.7+
- FastAPI
- Vosk语音模型

## 安装和配置

1. 安装PlatformIO: `pip install platformio`
2. 复制Vosk模型到`model/`目录
3. 配置音频输出路径
4. 运行后端服务: `python main.py`

## 文件说明

- `main.cpp`: ESP32主程序，处理音频播放和WebSocket通信
- `main.py`: FastAPI后端服务
- `platformio.ini`: PlatformIO项目配置
- `static/index.html`: Web控制界面

## 使用说明

1. 启动后端服务: `python main.py`
2. 访问Web界面: `http://localhost:8000`
3. 连接ESP32设备
4. 发送语音命令进行控制
