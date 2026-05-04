@echo off
:: 1. 这里的路径换成你 Anaconda 的安装路径（通常在 C 盘或 D 盘）
set CONDA_PATH=E:\Anaconda

:: 2. 这里的路径换成你音频文件存放的文件夹
cd /d "D:\Desktop\luntui\esp32\esp32_audio_test\mp3_data"

echo --- 正在激活 Anaconda 环境 ---
call %CONDA_PATH%\Scripts\activate.bat

echo --- 正在启动音频网端 (Port 8080) ---
:: 获取 IP 地址，
ipconfig | findstr "IPv4"

python -m http.server 8080
pause