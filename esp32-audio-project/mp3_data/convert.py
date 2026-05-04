from pydub import AudioSegment
import os

# 这里的路径可以直接写文件名，因为脚本就在这个目录下
INPUT_FILE = "跌倒检测.mp3"  # 确保你的原始文件也在这里，或者改成正确的文件名
OUTPUT_FILE = "跌倒检测.wav"


def convert():
    if not os.path.exists(INPUT_FILE):
        print(f"找不到文件: {os.path.abspath(INPUT_FILE)}")
        return

    print(f"正在转换 {INPUT_FILE} ...")

    # 读取文件
    audio = AudioSegment.from_file(INPUT_FILE)

    # 核心转换逻辑：16000Hz, 单声道, 16bit (2字节)
    audio = audio.set_frame_rate(16000).set_channels(1).set_sample_width(2)

    # 导出为 WAV 格式
    audio.export(OUTPUT_FILE, format="wav")

    print("-" * 30)
    print(f"转换成功！")
    print(f"输出文件: {os.path.abspath(OUTPUT_FILE)}")
    print(f"参数确认: 采样率 {audio.frame_rate}Hz, 声道数 {audio.channels}")
    print("-" * 30)


if __name__ == "__main__":
    convert()