#!/usr/bin/env python3
"""讀取災區地圖資料（data/maps/quake_*）的小工具，給 NPU 搜尋演算法和除錯用。

    from map_tools import QuakeMap
    m = QuakeMap()                      # 讀 data/maps/quake_map.json 和三個圖層
    m.height_at(x, y)                   # 世界座標 (x 東, y 北) 那一格的最高點（公尺）
    m.cls_at(x, y)                      # 那一格的類別名稱，例如 'road_cut_off'
    m.to_cell(x, y) / m.to_world(col, row)
    grid = m.blocked(alt=20, margin=3)  # 2D 障礙格網：在 20 m 高度飛、保持 3 m 距離時不能進的格子
    m.ned(x, y) / m.from_ned(n, e)      # 世界座標 <-> PX4 NED

只需要 numpy、opencv-python（讀 16 位元 PNG）。直接執行本檔會印出地圖摘要。
"""
import json, math
from pathlib import Path
import numpy as np, cv2

MAP_DIR = Path(__file__).resolve().parent.parent / "data" / "maps"

class QuakeMap:
    def __init__(self, map_dir=MAP_DIR, name="quake"):
        d = Path(map_dir)
        self.meta = json.load(open(d / f"{name}_map.json", encoding="utf-8"))
        self.res = self.meta["resolution_m"]
        self.ox, self.oy = self.meta["origin_xy"]
        self.height = cv2.imread(str(d / self.meta["layers"]["height"]["file"]), cv2.IMREAD_UNCHANGED).astype(np.float32) / 100.0
        self.wire = cv2.imread(str(d / self.meta["layers"]["wires"]["file"]), cv2.IMREAD_UNCHANGED).astype(np.float32) / 100.0
        from PIL import Image                        # 調色盤 PNG 用 PIL 讀才拿得到原始類別編號
        self.sem = np.array(Image.open(d / self.meta["layers"]["semantic"]["file"]))
        self.H, self.W = self.height.shape
        self.classes = {int(k): v["name"] for k, v in self.meta["classes"].items()}
        self.class_id = {v: k for k, v in self.classes.items()}

    # ---- 座標換算
    def to_cell(self, x, y):
        """世界座標 -> (col, row)；row 0 是北邊"""
        col = int(math.floor((x - self.ox) / self.res))
        row = self.H - 1 - int(math.floor((y - self.oy) / self.res))
        return col, row
    def to_world(self, col, row):
        """(col, row) -> 那一格中心的世界座標"""
        return self.ox + (col + 0.5) * self.res, self.oy + (self.H - row - 0.5) * self.res
    def inside(self, col, row):
        return 0 <= col < self.W and 0 <= row < self.H
    @staticmethod
    def ned(x, y, z=0.0):
        """世界 (x 東, y 北, z 上) -> PX4 (north, east, down)"""
        return y, x, -z
    @staticmethod
    def from_ned(n, e, d=0.0):
        return e, n, -d

    # ---- 查詢
    def height_at(self, x, y):
        c, r = self.to_cell(x, y)
        return float(self.height[r, c]) if self.inside(c, r) else 0.0
    def cls_at(self, x, y):
        c, r = self.to_cell(x, y)
        return self.classes[int(self.sem[r, c])] if self.inside(c, r) else "outside"
    def wire_at(self, x, y):
        """那一格最低電線的高度（公尺），沒有電線回傳 None"""
        c, r = self.to_cell(x, y)
        v = float(self.wire[r, c]) if self.inside(c, r) else 0.0
        return v if v > 0 else None

    def blocked(self, alt, margin=3.0):
        """在固定高度 alt 飛行時的 2D 障礙格網（True = 不能進）。
        高度 >= alt - margin 的東西都算障礙，再往外膨脹 margin 公尺。
        電線：wires 圖層記的是那格最低的電線，上面最多還有約 3 m 的電線（通訊線到電力線），
        所以 alt - margin <= 最低電線 + 3 m 時也算障礙（高度圖裡已經含電線頂端，這裡是保險）。"""
        obst = (self.height >= alt - margin)
        wires = (self.wire > 0) & (alt - margin <= self.wire + 3.0)
        obst |= wires
        k = max(1, int(round(margin / self.res)))
        ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2*k+1, 2*k+1))
        return cv2.dilate(obst.astype(np.uint8), ker) > 0

    def summary(self):
        area = self.res * self.res
        print(f"地圖 {self.meta['world']}：{self.W} × {self.H} 格，每格 {self.res} m，"
              f"範圍 X {self.ox:.0f}～{self.ox + self.W*self.res:.0f}、Y {self.oy:.0f}～{self.oy + self.H*self.res:.0f} m")
        print(f"最高點 {self.height.max():.1f} m，有電線的格子 {(self.wire > 0).sum()} 格")
        for k, n in sorted(self.classes.items()):
            cnt = int((self.sem == k).sum())
            if cnt: print(f"  {k:2d} {n:20s} {cnt*area:8.0f} m²")

if __name__ == "__main__":
    m = QuakeMap(); m.summary()
    for alt in (15, 20, 30, 40):
        b = m.blocked(alt)
        print(f"在 {alt} m 高度飛（保持 3 m）：{b.mean()*100:.0f}% 的格子不能進")
