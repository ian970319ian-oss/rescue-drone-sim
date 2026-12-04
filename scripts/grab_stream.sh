#!/usr/bin/env bash
# 第 2 課：從 GStreamer 串流（UDP 5600）抓一張畫面存成 PNG（模擬開發板接收鏡頭畫面）
#
# 資料流：Gazebo 彩色相機 → PX4 GstCameraSystem（H.264 壓縮）→ UDP 5600 → 這支腳本
#
# 用法：bash grab_stream.sh            # 存到 Windows 下載資料夾的 camera_test/stream.png
#       bash grab_stream.sh live       # 開視窗即時看（電腦會卡的話就不要用）
PORT="${PORT:-5600}"
OUT_DIR="/mnt/c/Users/Ian Wang/Downloads/camera_test"
[ -d "/mnt/c/Users/Ian Wang/Downloads" ] || OUT_DIR="$HOME/camera_test"
mkdir -p "$OUT_DIR"
CAPS="application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96"

if [ "$1" = "live" ]; then
  exec gst-launch-1.0 udpsrc port="$PORT" caps="$CAPS" ! rtph264depay ! avdec_h264 ! videoconvert ! autovideosink sync=false
fi

echo "等待 UDP $PORT 的畫面…（最多 20 秒）"
timeout 20 gst-launch-1.0 -q udpsrc port="$PORT" caps="$CAPS" \
  ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert \
  ! pngenc snapshot=true ! filesink location="$OUT_DIR/stream.png"
if [ -s "$OUT_DIR/stream.png" ]; then
  echo "成功！存在：$OUT_DIR/stream.png"
else
  echo "20 秒內沒收到畫面。檢查：PX4 有沒有在跑、libGstCameraSystem.so 有沒有編出來、相機 topic 是不是預設名稱"
fi
