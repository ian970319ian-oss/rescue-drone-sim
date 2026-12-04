#!/usr/bin/env python3
"""
第 2 課：用 ROS 2 接收 Gazebo 的深度畫面（模擬開發板那一端）

資料流：Gazebo 深度相機 → ros_gz_bridge → ROS 2 topic /depth_camera → 這支程式

每秒印一次：
  - 收到幾張、解析度、格式
  - 把畫面切成 3 x 3 九宮格，每格算「中位數距離」和「高低差」
    高低差小 → 平坦（可以投放）；高低差大 → 有凸起物或斜坡
    （這就是開發板「平坦與障礙檢查」最簡單的版本，林希叡可以從這裡改起）

用法（要先 source ROS 2）：
  source /opt/ros/lyrical/setup.bash
  python3 depth_listener.py
"""
import array
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

FLAT_RANGE_M = 0.10      # 一格裡最高和最低差不到 10 cm，就當作平坦


def pct(sorted_vals, p):
    if not sorted_vals:
        return float("nan")
    k = min(len(sorted_vals) - 1, max(0, int(round(p * (len(sorted_vals) - 1)))))
    return sorted_vals[k]


class DepthListener(Node):
    def __init__(self):
        super().__init__("depth_listener")
        self.sub = self.create_subscription(Image, "/depth_camera", self.on_image, 10)
        self.count = 0
        self.last = None
        self.t0 = time.time()
        self.create_timer(1.0, self.report)
        self.get_logger().info("等待 /depth_camera …（ros_gz_bridge 要先開）")

    def on_image(self, msg):
        self.count += 1
        self.last = msg

    def report(self):
        msg = self.last
        if msg is None:
            self.get_logger().info("還沒收到深度畫面")
            return
        fps = self.count / max(1e-6, time.time() - self.t0)
        self.count, self.t0 = 0, time.time()
        w, h = msg.width, msg.height
        if msg.encoding != "32FC1":
            self.get_logger().warn(f"預期 32FC1，收到 {msg.encoding}")
            return
        d = array.array("f")
        d.frombytes(bytes(msg.data)[: w * h * 4])
        if msg.is_bigendian:
            d.byteswap()

        lines = [f"收到 {fps:.1f} 張/秒　{w}x{h}　{msg.encoding}",
                 "九宮格（中位數距離 m / 高低差 m）：",
                 "        左                中                右"]
        names = ["上", "中", "下"]
        for gy in range(3):
            cells = []
            for gx in range(3):
                vals = []
                for y in range(gy * h // 3, (gy + 1) * h // 3, 2):        # 每隔一列取樣，算快一點
                    base = y * w
                    for x in range(gx * w // 3, (gx + 1) * w // 3, 2):
                        v = d[base + x]
                        if 0 < v < math.inf:
                            vals.append(v)
                vals.sort()
                if not vals:
                    cells.append("     量不到      ")
                    continue
                med = pct(vals, 0.5)
                spread = pct(vals, 0.95) - pct(vals, 0.05)
                tag = "平" if spread < FLAT_RANGE_M else "不平"
                cells.append(f"{med:5.2f}/{spread:4.2f} {tag:　<2}")
            lines.append(f"  {names[gy]}  " + "  ".join(cells))
        self.get_logger().info("\n".join(lines))


def main():
    rclpy.init()
    node = DepthListener()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
