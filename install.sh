#!/bin/bash
# 把模型與場景複製到 PX4 的資料夾
set -e
REPO="$(cd "$(dirname "$0")" && pwd)"
PX4="${PX4_DIR:-$HOME/PX4-Autopilot}"
GZ="$PX4/Tools/simulation/gz"

if [ ! -d "$GZ/models" ] || [ ! -d "$GZ/worlds" ]; then
  echo "找不到 $GZ"
  echo "請先安裝 PX4-Autopilot，或指定位置：PX4_DIR=<路徑> bash install.sh"
  exit 1
fi

for m in "$REPO"/models/*/; do
  name="$(basename "$m")"
  rm -rf "$GZ/models/$name"
  cp -r "$m" "$GZ/models/$name"
  echo "✔ 模型 $name"
done

for w in "$REPO"/worlds/*.sdf; do
  cp "$w" "$GZ/worlds/"
  echo "✔ 場景 $(basename "$w")"
done

chmod +x "$REPO"/scripts/*.sh 2>/dev/null || true
echo "完成。啟動方式見 README.md"
