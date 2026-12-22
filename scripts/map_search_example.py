#!/usr/bin/env python3
"""範例：用地圖資料在固定高度做 A* 找路（只是示範地圖怎麼用，不是正式的搜尋演算法）。

    python3 scripts/map_search_example.py                 # 從起降點 H 飛到 (-200, 200)，高度 20 m
    python3 scripts/map_search_example.py -150 120 15     # 目標 x y 和飛行高度

輸出：航點（世界座標與 PX4 NED），並把路線畫在 map_search_example.png。
"""
import sys, heapq, math
import numpy as np, cv2
from PIL import Image
from map_tools import QuakeMap, MAP_DIR

def astar(blocked, start, goal):
    H, W = blocked.shape
    moves = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    g = {start: 0.0}; came = {}; pq = [(0.0, start)]
    while pq:
        _, cur = heapq.heappop(pq)
        if cur == goal:
            path = [cur]
            while cur in came: cur = came[cur]; path.append(cur)
            return path[::-1]
        for dc, dr, cost in moves:
            nx, ny = cur[0] + dc, cur[1] + dr
            if not (0 <= nx < W and 0 <= ny < H) or blocked[ny, nx]: continue
            ng = g[cur] + cost
            if ng < g.get((nx, ny), 1e18):
                g[(nx, ny)] = ng; came[(nx, ny)] = cur
                heapq.heappush(pq, (ng + math.hypot(goal[0]-nx, goal[1]-ny), (nx, ny)))
    return None

def simplify(cells, blocked):
    """把格子路徑縮成少數航點：只要兩點連線不碰障礙就跳過中間的點"""
    def clear(a, b):
        n = int(max(abs(b[0]-a[0]), abs(b[1]-a[1]))) + 1
        for t in np.linspace(0, 1, n):
            c, r = int(round(a[0] + (b[0]-a[0])*t)), int(round(a[1] + (b[1]-a[1])*t))
            if blocked[r, c]: return False
        return True
    out = [cells[0]]; i = 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not clear(cells[i], cells[j]): j -= 1
        out.append(cells[j]); i = j
    return out

def main():
    a = [float(v) for v in sys.argv[1:]]
    gx, gy = (a[0], a[1]) if len(a) >= 2 else (-200.0, 200.0)
    alt = a[2] if len(a) >= 3 else 20.0
    m = QuakeMap()
    blocked = m.blocked(alt, margin=3.0)
    s, t = m.to_cell(0.0, 0.0), m.to_cell(gx, gy)
    for name, c in (("起點", s), ("終點", t)):
        if blocked[c[1], c[0]]:
            sys.exit(f"{name} 在 {alt} m 高度是障礙（太靠近建築、樹或電線），換個點或提高高度")
    path = astar(blocked, s, t)
    if not path: sys.exit(f"在 {alt} m 高度找不到路，試著提高高度")
    wps = simplify(path, blocked)
    L = sum(math.dist(m.to_world(*p), m.to_world(*q)) for p, q in zip(wps, wps[1:]))
    print(f"高度 {alt} m：A* 找到 {len(path)} 格的路，簡化成 {len(wps)} 個航點，總長 {L:.0f} m")
    for k, (c, r) in enumerate(wps):
        x, y = m.to_world(c, r); n, e, d = m.ned(x, y, alt)
        print(f"  WP{k}: 世界 x={x:7.1f} y={y:7.1f}  |  PX4 N={n:7.1f} E={e:7.1f} D={d:5.1f}")
    # 畫圖：語意圖當底，障礙（紅）、路線（藍）
    img = np.array(Image.open(MAP_DIR / "quake_semantic.png").convert("RGB"))
    img[blocked] = (0.55*img[blocked] + 0.45*np.array([230, 40, 40])).astype(np.uint8)
    pts = np.array(path, np.int32)
    cv2.polylines(img, [pts], False, (60, 160, 255), 1)
    for c, r in wps: cv2.circle(img, (c, r), 4, (0, 60, 255), -1)
    cv2.circle(img, s, 7, (255, 255, 255), 2); cv2.circle(img, t, 7, (255, 220, 0), 2)
    img = cv2.resize(img, None, fx=1.5, fy=1.5, interpolation=cv2.INTER_NEAREST)
    Image.fromarray(img).save("map_search_example.png")
    print("路線圖存成 map_search_example.png")

if __name__ == "__main__":
    main()
