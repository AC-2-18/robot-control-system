from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse
from fastapi.staticfiles import StaticFiles
import uvicorn
import json
import asyncio
import os
import io
import wave
import speech_recognition as sr
from vosk import Model, KaldiRecognizer

app = FastAPI()

# --- 配置路径 ---
audio_path = "D:/Desktop/luntui/esp32/esp32_audio_test/mp3_data"
# 挂载静态资源：用于存放机器人回复的音频文件和网页 UI
app.mount("/audio", StaticFiles(directory=audio_path), name="audio")
app.mount("/static", StaticFiles(directory="static"), name="static")

# --- 全局配置 ---
VOICE_SAMPLE_RATE = 16000  # 必须与 ESP32 的采样率完全一致

# 1. 初始化语音识别器
recognizer = sr.Recognizer()

# 2. 初始化 Vosk 离线模型
MODEL_PATH = "model"
if not os.path.exists(MODEL_PATH):
    print("【警告】找不到 Vosk 模型文件夹！请确保当前目录下有 'model' 文件夹。")
    rec = None
else:
    model = Model(MODEL_PATH)
    # 创建识别器实例：配置采样率为 16000Hz
    rec = KaldiRecognizer(model, VOICE_SAMPLE_RATE)


# --- WebSocket 连接管理 ---
class ConnectionManager:
    """管理所有在线的客户端（ESP32 和 Web 控制端）"""

    def __init__(self):
        self.active_connections: list[WebSocket] = []

    async def connect(self, websocket: WebSocket):
        await websocket.accept()
        self.active_connections.append(websocket)

    def disconnect(self, websocket: WebSocket):
        if websocket in self.active_connections:
            self.active_connections.remove(websocket)

    async def broadcast(self, message: str):
        """向所有连接的设备发送消息（如：将识别结果发给网页）"""
        for connection in self.active_connections:
            try:
                await connection.send_text(message)
            except Exception:
                pass  # 忽略已失效的连接


manager = ConnectionManager()


# --- 业务逻辑 ---

async def run_stt_cloud(pcm_data):
    """
    备用识别逻辑：将 PCM 数据封装成 WAV 格式进行云端或高级识别
    此处主要修正了原代码中 SAMPLE_RATE 未定义的问题
    """
    try:
        with io.BytesIO() as wav_io:
            with wave.open(wav_io, 'wb') as f:
                f.setnchannels(1)
                f.setsampwidth(2)
                f.setframerate(VOICE_SAMPLE_RATE)  # 使用全局变量
                f.writeframes(pcm_data)
            wav_io.seek(0)

            with sr.AudioFile(wav_io) as source:
                audio = recognizer.record(source)
                # 注意：recognize_google 需要科学上网，建议主用 Vosk
                text = await asyncio.to_thread(recognizer.recognize_google, audio, language='zh-CN')
                if text:
                    print(f"云端识别结果: {text}")
                    await manager.broadcast(json.dumps({"stt_text": text}))
    except Exception:
        pass


@app.get("/")
async def get():
    """主页：加载 static 目录下的 index.html"""
    with open("static/index.html", "r", encoding="utf-8") as f:
        return HTMLResponse(f.read())


@app.get("/list-audio")
async def list_audio():
    """扫描音频目录，返回可供播放的音频列表"""
    if not os.path.exists(audio_path):
        return {"audios": []}
    files = [f for f in os.listdir(audio_path) if f.endswith('.mp3')]
    return {"audios": files}


# --- WebSocket 核心网关 ---

@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await manager.connect(websocket)
    print(f"新设备连接成功: {websocket.client.host}")

    try:
        while True:
            # 接收消息（可能是 ESP32 发来的音频二进制，也可能是网页发来的文本命令）
            message = await websocket.receive()

            # 情况 A: 收到文本 JSON（通常来自网页或 ESP32 的状态数据）
            if "text" in message:
                data = message["text"]
                # 将控制指令或状态透传广播给所有设备
                await manager.broadcast(data)

            # 情况 B: 收到二进制字节流（来自 ESP32 的麦克风数据）
            elif "bytes" in message:
                audio_data = message["bytes"]

                # 确保 Vosk 模型加载成功
                if rec:
                    # 在子线程中运行耗时的识别算法，避免阻塞 WebSocket 接收循环
                    # AcceptWaveform 返回 True 表示一句话结束了
                    if await asyncio.to_thread(rec.AcceptWaveform, audio_data):
                        result = json.loads(rec.Result())
                        text = result.get("text", "").replace(" ", "")

                        if text:
                            print(f"识别结果: {text}")
                            # 将识别到的文字广播给网页 UI 显示
                            await manager.broadcast(json.dumps({
                                "type": "stt",
                                "stt_text": text
                            }))
                    else:
                        # 如果需要“边说边显”的效果，可以处理 PartialResult
                        # partial = json.loads(rec.PartialResult())
                        pass

    except WebSocketDisconnect:
        manager.disconnect(websocket)
        print("设备连接已断开")
    except Exception as e:
        print(f"WebSocket 异常: {e}")
        manager.disconnect(websocket)


if __name__ == "__main__":
    # 允许局域网内所有设备访问（手机/ESP32）
    uvicorn.run(app, host="0.0.0.0", port=8000)