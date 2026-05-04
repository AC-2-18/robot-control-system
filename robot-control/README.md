# Robot Control Project

这是一个基于Python的机器人控制平台，提供Web界面和语音控制功能。

## 项目概述

- **语言**: Python
- **框架**: FastAPI, WebSocket
- **语音识别**: Vosk离线识别
- **音频处理**: 支持MP3/WAV播放
- **Web界面**: 基于HTML/CSS/JavaScript

## 项目结构

```
robot-control/
├── main.py                # 主程序
├── requirements.txt       # 依赖
├── model/                 # 语音模型
│   ├── am/               # AM模型
│   ├── conf/             # 配置文件
│   ├── graph/            # 图模型
│   └── ivector/          # i-vector模型
├── static/                # 静态资源
│   ├── index.html        # Web界面
│   ├── robot.glb         # 机器人3D模型
│   └── robot-v2.glb      # 机器人3D模型
└── utils/                 # 工具函数
```

## 主要功能

1. **Web控制界面**: 提供直观的机器人控制界面
2. **语音识别**: 支持中文语音命令识别
3. **音频播放**: 播放预定义的音频响应
4. **实时通信**: 通过WebSocket实现实时控制
5. **3D可视化**: 显示机器人状态和动作

## 运行要求

### 软件要求
- Python 3.7+
- FastAPI
- Vosk语音识别库
- SpeechRecognition
- WebSockets

### 依赖安装

```bash
pip install -r requirements.txt
```

## 运行服务

```bash
python main.py
```

服务将在 `http://localhost:8000` 启动。

## 文件说明

- `main.py`: FastAPI后端服务，处理WebSocket通信和语音识别
- `requirements.txt`: 项目依赖列表
- `static/index.html`: Web控制界面
- `model/`: Vosk语音识别模型

## 使用说明

1. 启动服务: `python main.py`
2. 访问Web界面: `http://localhost:8000`
3. 连接WebSocket: 自动建立连接
4. 发送语音命令或控制指令
