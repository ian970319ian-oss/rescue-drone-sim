#!/usr/bin/env python3
"""
把 Gazebo 相機的「一張畫面」存成 PNG 圖片（第 1 課）

不用開 Gazebo 視窗，也能確認相機看到什麼：
  rgb.png         彩色相機畫面
  depth.png       深度畫面（越亮 = 越近，黑色 = 量不到）
並在終端機印出深度數值（中心點幾公尺、最近、最遠）。

用法：
  python3 save_camera.py                 # 存到 Windows 下載資料夾的 camera_test
  python3 save_camera.py 輸出資料夾

只用 Python 內建功能 + Gazebo 自帶的 Python 介面（gz.transport / gz.msgs），不用另外裝套件。
"""
import array
import os
import struct
import subprocess
import sys
import time
import zlib

DEPTH_TOPIC = "/depth_camera"


def find_rgb_topic():
    """彩色相機用預設 topic（第 2 課起），名字很長，直接從 gz topic -l 找"""
    try:
        out = subprocess.run(["gz", "topic", "-l"], capture_output=True, text=True, timeout=10).stdout
    except Exception:
        out = ""
    for t in out.split():
        if t.endswith("/sensor/rgb_camera/image") or t == "/rgb_camera/image":
            return t
    return "/rgb_camera/image"


RGB_TOPIC = find_rgb_topic()

# ---- 找 Gazebo 的 Python 介面（不同 Gazebo 版本的名字不一樣） ----
# Jetty（gz sim 10.x）以後：gz.transport / gz.msgs（沒有版本號）
# 更早的版本：gz.transport13 / gz.msgs10 這種帶版本號的名字
Node = Image = None
for tmod, mmod in (("gz.transport", "gz.msgs"), ("gz.transport15", "gz.msgs12"), ("gz.transport14", "gz.msgs11"),
                   ("gz.transport13", "gz.msgs10"), ("gz.transport12", "gz.msgs9")):
    try:
        Node = __import__(tmod, fromlist=["Node"]).Node
        Image = __import__(f"{mmod}.image_pb2", fromlist=["Image"]).Image
        print(f"使用 {tmod} / {mmod}")
        break
    except (ImportError, AttributeError):
        continue
if Node is None:
    sys.exit("找不到 Gazebo 的 Python 介面。先執行 `gz sim --version` 看版本：\n"
             "  10.x（Jetty）：sudo apt install python3-gz-transport15 python3-gz-msgs12\n"
             "  8.x（Harmonic）：sudo apt install python3-gz-transport13 python3-gz-msgs10")


def write_png(path, width, height, rows, channels):
    """最簡單的 PNG 寫法：每列前面加 0（不壓縮過濾），整個用 zlib 壓"""
    raw = b"".join(b"\x00" + r for r in rows)
    color = {1: 0, 3: 2}[channels]

    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n")
        f.write(chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, color, 0, 0, 0)))
        f.write(chunk(b"IDAT", zlib.compress(raw, 6)))
        f.write(chunk(b"IEND", b""))


got = {}


def on_rgb(msg):
    got.setdefault("rgb", msg)


def on_depth(msg):
    got.setdefault("depth", msg)


def save_rgb(msg, out):
    w, h = msg.width, msg.height
    data = bytes(msg.data)
    step = msg.step or w * 3
    rows = [data[y * step: y * step + w * 3] for y in range(h)]
    write_png(os.path.join(out, "rgb.png"), w, h, rows, 3)
    print(f"彩色畫面：{w} x {h} → rgb.png")


def save_depth(msg, out):
    w, h = msg.width, msg.height
    d = array.array("f")
    d.frombytes(bytes(msg.data)[: w * h * 4])
    valid = [v for v in d if 0 < v < float("inf")]
    if not valid:
        print("深度畫面全部量不到（可能離地太近或太遠）")
        return
    lo, hi = min(valid), max(valid)
    span = (hi - lo) or 1.0
    rows = []
    for y in range(h):
        row = bytearray(w)
        for x in range(w):
            v = d[y * w + x]
            if 0 < v < float("inf"):
                row[x] = int(255 - 215 * (v - lo) / span)   # 近 = 亮、遠 = 暗
        rows.append(bytes(row))
    write_png(os.path.join(out, "depth.png"), w, h, rows, 1)
    center = d[(h // 2) * w + w // 2]
    print(f"深度畫面：{w} x {h} → depth.png")
    print(f"  正中央：{center:.2f} m　最近：{lo:.2f} m　最遠：{hi:.2f} m")
    print(f"  量不到的像素：{w * h - len(valid)} / {w * h}")


def main():
    default = "/mnt/c/Users/Ian Wang/Downloads/camera_test"
    out = sys.argv[1] if len(sys.argv) > 1 else (default if os.path.isdir(os.path.dirname(default)) else "camera_test")
    os.makedirs(out, exist_ok=True)

    print(f"彩色相機 topic：{RGB_TOPIC}")
    node = Node()
    ok1 = node.subscribe(Image, RGB_TOPIC, on_rgb)
    ok2 = node.subscribe(Image, DEPTH_TOPIC, on_depth)
    if not (ok1 and ok2):
        sys.exit("訂閱失敗，請確認模擬有在跑（gz topic -l 看得到相機的 topic）")

    print("等待相機畫面…（模擬要在跑，而且不是暫停狀態）")
    t0 = time.time()
    while len(got) < 2 and time.time() - t0 < 20:
        time.sleep(0.1)
    if "rgb" in got:
        save_rgb(got["rgb"], out)
    else:
        print(f"20 秒內沒收到 {RGB_TOPIC}")
    if "depth" in got:
        save_depth(got["depth"], out)
    else:
        print(f"20 秒內沒收到 {DEPTH_TOPIC}")
    print(f"圖片存在：{out}")


if __name__ == "__main__":
    main()
