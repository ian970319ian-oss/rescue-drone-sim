#!/usr/bin/env python3
"""把觀察攝影機的畫面錄成 mp4（不開 Gazebo 視窗）。按 Ctrl + C 停止並存檔。"""
import subprocess, sys, time
from pathlib import Path
from gz.transport import Node
from gz.msgs.image_pb2 import Image

OUT = Path("/mnt/c/Users/Ian Wang/Downloads/camera_test")
OUT.mkdir(parents=True, exist_ok=True)
out_file = OUT / time.strftime("drop_%m%d_%H%M%S.mp4")
TOPIC = "/observer/image"
FPS = 15

ff = None
frames = 0

def on_image(msg):
    global ff, frames
    if ff is None:
        ff = subprocess.Popen(
            ["ffmpeg", "-loglevel", "error", "-y",
             "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{msg.width}x{msg.height}", "-r", str(FPS), "-i", "-",
             "-c:v", "libx264", "-preset", "ultrafast", "-pix_fmt", "yuv420p",
             str(out_file)],
            stdin=subprocess.PIPE)
        print(f"開始錄影 {msg.width}x{msg.height} → {out_file}")
    ff.stdin.write(msg.data)
    frames += 1
    if frames % (FPS * 5) == 0:
        print(f"  已錄 {frames // FPS} 秒（模擬時間）")

node = Node()
if not node.subscribe(Image, TOPIC, on_image):
    sys.exit(f"錯誤：訂閱 {TOPIC} 失敗")
print(f"等待 {TOPIC} 的畫面 ...（Ctrl + C 停止）")
try:
    while True:
        time.sleep(0.5)
except KeyboardInterrupt:
    pass
if ff:
    ff.stdin.close(); ff.wait()
    print(f"\n✔ 已存檔：{out_file}（{frames} 格，約 {frames // FPS} 秒）")
else:
    print("\n沒收到任何畫面：PX4 有沒有用 rescue_lesson4 啟動？用 gz topic -l | grep observer 檢查")
