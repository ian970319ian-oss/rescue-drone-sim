"""Export map layers of the quake district for the NPU map-search module.
  quake_height.png    uint16, 每格最高點高度（公分），俯視算出：建築、瓦礫、樹、車、電線桿都算
  quake_semantic.png  uint8 調色盤 PNG，每格是什麼（類別表在 quake_map.json）
  quake_wires.png     uint16, 有架空電線的格子 = 那格電線的最低高度（公分），0 = 沒電線
  quake_map.json / quake_map.yaml  解析度、原點、座標換算、類別表
Grid: 0.5 m, row 0 = 北邊, col 0 = 西邊. World frame = Gazebo world of tainan_quake_yule (ENU, origin = H)."""
import json, math, numpy as np, cv2, os
from PIL import Image
from fly_dz import heightmap, X0, Y0, X1, Y1, RES

OUT = '/home/claude/work/repo_add/data/maps'
PL = json.load(open('/home/claude/work/plan.json')); LX, LY = PL['launch']['x'], PL['launch']['y']
D = json.load(open('/home/claude/work/district.json'))
os.makedirs(OUT, exist_ok=True)

hm = heightmap()                      # (rows, cols) metres, row 0 = Y1 (north)
H, W = hm.shape
print('grid', W, 'x', H, 'cells')

def px(x, y):                         # world (H frame) -> pixel (col, row) float
    return ((x - X0) / RES, (Y1 - y) / RES)
def ppts(pts, shift=True):            # plan coords (campus frame) -> int pixel polygon (x16 subpixel)
    a = np.array([px(p[0] - LX, p[1] - LY) if shift else px(*p) for p in pts])
    return np.round(a * 16).astype(np.int32)

CLASSES = [
    (0, 'outside',          '地圖範圍外',                 (0, 0, 0)),
    (1, 'ground',           '一般地面／鋪面',             (200, 196, 186)),
    (2, 'road',             '道路（車輛可到達）',         (120, 120, 125)),
    (3, 'road_cut_off',     '道路（被堵住、車輛到不了）', (190, 110, 110)),
    (4, 'green',            '草地／校園空地',             (140, 195, 120)),
    (5, 'building',         '建築（完好或龜裂）',         (236, 226, 200)),
    (6, 'building_leaning', '建築（傾斜）',               (245, 160, 70)),
    (7, 'building_partial', '建築（局部倒塌）',           (225, 95, 55)),
    (8, 'building_collapsed','建築（完全倒塌）',          (110, 50, 40)),
    (9, 'rubble',           '瓦礫堆',                     (150, 130, 110)),
    (10, 'vehicle',         '汽機車',                     (40, 90, 200)),
    (11, 'pole',            '電線桿',                     (20, 20, 20)),
    (12, 'tree',            '樹',                         (40, 120, 50)),
]
sem = np.zeros((H, W), np.uint8)
def fill(pts, v, shift=True):
    cv2.fillPoly(sem, [ppts(pts, shift)], int(v), lineType=cv2.LINE_8, shift=4)

# base: everything inside the district is ground
sem[:, :] = 1
for g in D['no_fill']: fill(g, 4)
# roads: draw each 5 m piece with its width; reachable vs cut off
for pc in PL['pieces']:
    a = px(pc['a'][0] - LX, pc['a'][1] - LY); b = px(pc['b'][0] - LX, pc['b'][1] - LY)
    th = max(1, int(round(pc['w'] / RES)))
    cv2.line(sem, (int(round(a[0])), int(round(a[1]))), (int(round(b[0])), int(round(b[1]))), 2 if pc['veh_reach'] else 3, th)
DMG = dict(intact=5, cracked=5, leaning=6, partial=7, collapsed=8)
for b in PL['blds']:
    for g in b['debris']: fill(g, 9)
for b in PL['blds']: fill(b['poly'], DMG[b['dmg']])
for o in PL['cars']:
    l, w = (4.4, 1.8) if o['kind'] == 'car' else (1.9, 0.7)
    if o['kind'] == 'scooter': continue          # scooters are too small for a 0.5 m grid, they still show in the height layer
    c, s = math.cos(o['yaw']), math.sin(o['yaw'])
    pts = [(o['x'] + dx*c - dy*s, o['y'] + dx*s + dy*c) for dx, dy in ((-l/2, -w/2), (l/2, -w/2), (l/2, w/2), (-l/2, w/2))]
    fill(pts, 10)
for p in PL['poles']:
    if p['fallen']:
        a = px(p['line'][0][0] - LX, p['line'][0][1] - LY); b = px(p['line'][1][0] - LX, p['line'][1][1] - LY)
        cv2.line(sem, tuple(int(round(v)) for v in a), tuple(int(round(v)) for v in b), 11, 1)
    else:
        c = px(p['x'] - LX, p['y'] - LY); ri, ci = int(c[1]), int(c[0])
        if 0 <= ri < H and 0 <= ci < W: sem[ri, ci] = 11
# trees: tall things on open ground that are not one of the above
tree = (hm > 2.0) & np.isin(sem, [1, 2, 3, 4])
tree = cv2.morphologyEx(tree.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
sem[tree] = 12

# wires: catenaries between standing poles (5 conductors), and spans dropping to a fallen pole
poles = PL['poles']
wire_cm = np.zeros((H, W), np.uint16)
ATT = [8.93, 8.93, 8.93, 6.0, 6.0]
def span(a, c, down):
    pa, pc_ = poles[a], poles[c]
    L = math.hypot(pa['x'] - pc_['x'], pa['y'] - pc_['y'])
    n = max(2, int(L / (RES * 0.5)))
    for k in range(5):
        za, zc = ATT[k], ATT[k]
        if pa['fallen']: za = 0.3
        if pc_['fallen']: zc = 0.3
        sag = (0.6 + 0.02 * L) if down else (0.25 + 0.012 * L)
        for i in range(n + 1):
            t = i / n
            x = pa['x'] + (pc_['x'] - pa['x']) * t - LX; y = pa['y'] + (pc_['y'] - pa['y']) * t - LY
            z = max(0.1, za + (zc - za) * t - sag * 4 * t * (1 - t))
            cx, cy = px(x, y); ci, ri = int(cx), int(cy)
            if 0 <= ri < H and 0 <= ci < W:
                v = int(z * 100)
                wire_cm[ri, ci] = v if wire_cm[ri, ci] == 0 else min(wire_cm[ri, ci], v)
for a, c in PL['wires']: span(a, c, False)
for a, c in PL['wires_down']: span(a, c, True)

# height layer: rendered heights, plus the top of every wire (thin wires are not reliably rendered at 0.5 m)
height = hm.copy()
wire_top = np.zeros_like(height)
for a, c in PL['wires']:
    pa, pc_ = poles[a], poles[c]
    p1 = px(pa['x'] - LX, pa['y'] - LY); p2 = px(pc_['x'] - LX, pc_['y'] - LY)
    tmp = np.zeros((H, W), np.uint8); cv2.line(tmp, tuple(int(round(v)) for v in p1), tuple(int(round(v)) for v in p2), 1, 1)
    wire_top[tmp > 0] = np.maximum(wire_top[tmp > 0], 8.93 - 0.25)
height = np.maximum(height, wire_top)
height_cm = np.clip(np.round(height * 100), 0, 65535).astype(np.uint16)

# write layers
cv2.imwrite(f'{OUT}/quake_height.png', height_cm)
cv2.imwrite(f'{OUT}/quake_wires.png', wire_cm)
im = Image.fromarray(sem, 'P')
pal = [0] * 768
for v, _, _, rgb in CLASSES: pal[v*3:v*3+3] = list(rgb)
im.putpalette(pal); im.save(f'{OUT}/quake_semantic.png')

meta = dict(
    world='tainan_quake_yule',
    frame='Gazebo 世界座標（ENU，公尺）；原點 (0,0) = 起降點 H；+X 東、+Y 北、+Z 上',
    px4_ned='PX4 north = 世界 +Y，east = 世界 +X，down = −高度（原點同為 H）',
    gps_origin=dict(lat=22.9940605, lon=120.2157978, alt_m=12.0),
    resolution_m=RES, width=W, height=H,
    origin_xy=[X0, Y0],
    origin_note='origin_xy = 左下角那一格「左下角」的世界座標（跟 ROS map_server 相同）',
    pixel_to_world='x = origin_x + (col + 0.5) * res ; y = origin_y + (height - row - 0.5) * res',
    world_to_pixel='col = floor((x - origin_x) / res) ; row = height - 1 - floor((y - origin_y) / res)',
    layers=dict(
        height=dict(file='quake_height.png', type='uint16 灰階', unit='公分', meaning='那一格從上往下看到的最高點（建築、瓦礫、樹、車、電線桿、電線頂端）'),
        semantic=dict(file='quake_semantic.png', type='uint8 調色盤 PNG（像素值 = 類別編號）', meaning='那一格是什麼，見 classes'),
        wires=dict(file='quake_wires.png', type='uint16 灰階', unit='公分', meaning='有架空電線經過的格子 = 那格最低一條電線的高度；0 = 沒有電線')),
    classes={str(v): dict(name=n, zh=z, color=list(c)) for v, n, z, c in CLASSES},
    notes=['高度圖是 2.5D：只記每格最高點，屋簷下、樹冠下、斜掛樓板下方的空間不算可飛',
           '機車太小沒有畫進語意圖，但在高度圖裡有（約 1.1 m）',
           '受困者和投放點不在地圖資料裡（那是要找的答案），在 data/quake_ground_truth.json',
           '語意圖含損毀資訊與道路是否被堵：算是「災後完整資訊」，給搜尋演算法用到什麼程度由使用者決定'],
)
json.dump(meta, open(f'{OUT}/quake_map.json', 'w'), ensure_ascii=False, indent=1)
with open(f'{OUT}/quake_map.yaml', 'w') as f:     # ROS map_server style (height image as a convenience occupancy at 2 m)
    f.write(f'# ROS map_server 格式：occupancy 用的是 quake_occupancy_2m.png（高度 > 2 m 的格子 = 佔據）\n')
    f.write(f'image: quake_occupancy_2m.png\nresolution: {RES}\norigin: [{X0}, {Y0}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n')
occ = np.where(height > 2.0, 0, 254).astype(np.uint8)
occ[sem == 0] = 205
cv2.imwrite(f'{OUT}/quake_occupancy_2m.png', occ)

from collections import Counter
cnt = Counter(sem.ravel().tolist())
for v, n, z, _ in CLASSES: print(f'{v:2d} {z:16s} {cnt.get(v, 0)*RES*RES:8.0f} m²')
print('max height', height.max(), 'wire cells', int((wire_cm > 0).sum()))
np.save('/home/claude/work/q_height.npy', height); np.save('/home/claude/work/q_sem.npy', sem)
