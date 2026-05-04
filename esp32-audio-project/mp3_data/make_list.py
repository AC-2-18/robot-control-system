import os

# 获取脚本文件所在的绝对路径
current_dir = os.path.dirname(os.path.abspath(__file__))
# 切换 Python 的工作目录到脚本所在目录
os.chdir(current_dir)

# 扫描当前目录下所有 mp3
files = [f for f in os.listdir('.') if f.endswith('.mp3')]

# 将文件名存入 list.txt
with open('list.txt', 'w') as f:
    for filename in files:
        f.write(filename + '\n')
print("清单已更新，共有", len(files), "个语音包")