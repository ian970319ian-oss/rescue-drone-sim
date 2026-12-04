#!/usr/bin/env python3
"""第 4 課：無人機懸停在 8 m 時，檢查朝下相機有沒有被箱子或腳架擋到。
結果存到 下載/camera_test/check_rgb.png"""
import array, math, subprocess, sys, threading
from pathlib import Path
from gz.transport import Node
from gz.msgs.image_pb2 import Image

OUT = Path("/mnt/c/Users/Ian Wang/Downloads/camera_test")
OUT.mkdir(parents=True, exist_ok=True)

topics = subprocess.run(["gz", "topic", "-l"], capture_output=True,
                        text=True, timeout=20).stdout.split()
rgb_t = [t for t in topics if "x500_rescue_grip" in t and t.endswith("/image")
         and "depth" not in t]
if not rgb_t:
    sys.exit("找不到 x500_rescue_grip 的彩色相機 topic，PX4 有沒有用 gz_x500_rescue_grip 啟動？")
depth_t = "/depth_camera"

got, done = {}, {k: threading.Event() for k in ("rgb", "depth")}
def keep(name):
    def cb(msg):
        if name not in got:
            got[name] = msg; done[name].set()
    return cb
node = Node()
node.subscribe(Image, rgb_t[0], keep("rgb"))
node.subscribe(Image, depth_t, keep("depth"))
for k in done:
    if not done[k].wait(15):
        sys.exit(f"15 秒內沒收到 {k} 畫面")

# 彩色：數橘色（箱子）像素，並存成 png
m = got["rgb"]; d = m.data
orange = sum(1 for i in range(0, len(d) - 2, 3)
             if d[i] > 180 and 60 < d[i+1] < 160 and d[i+2] < 70)
png = OUT / "check_rgb.png"
subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo",
                "-pix_fmt", "rgb24", "-s", f"{m.width}x{m.height}", "-i", "-",
                "-frames:v", "1", str(png)], input=bytes(d), check=False)

# 深度：量不到的像素、最近距離
z = got["depth"]; a = array.array("f"); a.frombytes(z.data)
bad = sum(1 for v in a if not math.isfinite(v) or v <= 0)
ok = sorted(v for v in a if math.isfinite(v) and v > 0)
near = ok[0] if ok else float("nan")
mid = ok[len(ok)//2] if ok else float("nan")

print(f"彩色畫面 {m.width}x{m.height}")
print(f"  橘色（箱子）像素：{orange}   {'✔ 沒擋到' if orange < 20 else '✘ 箱子進到畫面了'}")
print(f"深度畫面 {z.width}x{z.height}")
print(f"  量不到的像素：{bad}   {'✔' if bad == 0 else '✘ 可能拍到腳架或箱子'}")
print(f"  最近距離 {near:.2f} m、中位數 {mid:.2f} m   "
      f"{'✔' if near > 5 else '✘ 有東西離相機很近（腳架或箱子）'}")
print(f"彩色截圖：{png}")
