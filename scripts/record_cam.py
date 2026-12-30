#!/usr/bin/env python3
"""把 Gazebo 相機畫面錄成 mp4（不開 Gazebo 視窗）。按 Ctrl + C 停止並存檔。

    python3 scripts/record_cam.py down            # 無人機往下看的彩色相機 rgb_camera（640×480）
    python3 scripts/record_cam.py chase           # 第三人稱跟拍相機（要用 x500_rescue_chase 起飛）
    python3 scripts/record_cam.py down chase      # 兩台一起錄，各存一個檔
    python3 scripts/record_cam.py observer        # 九宮格 rescue_lesson4 的固定觀察攝影機
    python3 scripts/record_cam.py /某個/topic     # 任何 gz 影像 topic

存到 Windows「下載\\camera_test\\」，檔名像 down_1230_1415.mp4。
影片長度 = 模擬時間（電腦跟不上時模擬會變慢，但影片看起來還是正常速度）。
"""
import subprocess, sys, time, re
from pathlib import Path
try:                                         # 你的電腦（Gazebo Jetty）是這個寫法，跟 record_view.py 一樣
    from gz.transport import Node
    from gz.msgs.image_pb2 import Image
except ImportError:                          # 其他版本的 Gazebo
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image

OUT = Path("/mnt/c/Users/Ian Wang/Downloads/camera_test")
if not OUT.parent.exists():
    OUT = Path.home() / "camera_test"
OUT.mkdir(parents=True, exist_ok=True)
FPS = 15                                     # 三台相機都是每秒 15 張

def list_topics():
    try:
        return subprocess.run(["gz", "topic", "-l"], capture_output=True, text=True, timeout=20).stdout.split()
    except Exception:
        return []

def find_topic(mode, topics):
    if mode.startswith("/"):
        return mode
    pattern = {"down": r"/sensor/rgb_camera/image$", "chase": r"^/chase/image$", "observer": r"^/observer/image$"}.get(mode)
    if pattern is None:
        sys.exit(f"不認得「{mode}」：請用 down、chase、observer，或直接給 topic（/ 開頭）")
    hit = [t for t in topics if re.search(pattern, t)]
    return hit[0] if hit else None

class Recorder:
    def __init__(self, name, topic):
        self.name, self.topic = name, topic
        self.file = OUT / time.strftime(f"{name}_%m%d_%H%M%S.mp4")
        self.ff, self.frames = None, 0
    def __call__(self, msg):
        if self.ff is None:
            self.ff = subprocess.Popen(
                ["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
                 "-s", f"{msg.width}x{msg.height}", "-r", str(FPS), "-i", "-",
                 "-c:v", "libx264", "-preset", "ultrafast", "-crf", "20", "-pix_fmt", "yuv420p", str(self.file)],
                stdin=subprocess.PIPE)
            print(f"[{self.name}] 開始錄影 {msg.width}x{msg.height} → {self.file}")
        self.ff.stdin.write(msg.data)
        self.frames += 1
        if self.frames % (FPS * 10) == 0:
            print(f"[{self.name}] 已錄 {self.frames // FPS} 秒")
    def close(self):
        if self.ff:
            self.ff.stdin.close(); self.ff.wait()
            print(f"✔ [{self.name}] 已存檔：{self.file}（{self.frames} 格，約 {self.frames // FPS} 秒）")
        else:
            print(f"✘ [{self.name}] 沒收到任何畫面（{self.topic}）")

def main():
    modes = sys.argv[1:] or ["down"]
    print("尋找相機 topic ...")
    topics = []
    for _ in range(10):                      # PX4 剛啟動時 topic 可能還沒出來，等一下
        topics = list_topics()
        if all(find_topic(m, topics) for m in modes): break
        time.sleep(2)
    node, recs = Node(), []
    for m in modes:
        t = find_topic(m, topics)
        if not t:
            hint = {"down": "PX4 有沒有在跑？PX4_SIM_MODEL 要用 gz_x500_rescue、gz_x500_rescue_grip 或 gz_x500_rescue_chase",
                    "chase": "跟拍相機只有 x500_rescue_chase 有：啟動 PX4 時用 PX4_SIM_MODEL=gz_x500_rescue_chase",
                    "observer": "觀察攝影機只在 rescue_lesson4 世界裡"}.get(m, "用 gz topic -l 看有哪些 topic")
            sys.exit(f"找不到「{m}」的相機 topic。{hint}")
        name = m.strip("/").replace("/", "_") if m.startswith("/") else m
        r = Recorder(name, t); recs.append(r)
        if not node.subscribe(Image, t, r):
            sys.exit(f"訂閱 {t} 失敗")
        print(f"[{name}] 訂閱 {t}")
    print("錄影中 ...（Ctrl + C 停止並存檔）")
    try:
        while True: time.sleep(0.5)
    except KeyboardInterrupt:
        print()
    for r in recs: r.close()

if __name__ == "__main__":
    main()
