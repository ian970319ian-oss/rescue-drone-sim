"""Move every drop zone to the nearest spot that is really flat in the built 3D world:
nothing taller than 0.3 m within CLEAR_R (trees, signs, balconies, scooters, rubble), and >= 3 m from overhead wires.
Updates dz/ground_truth.json in place (keeps the old position as 'planned_x/y')."""
import json, math, numpy as np, cv2
from fly_dz import heightmap, X0, Y0, X1, Y1, RES
CLEAR_R, WIRE_R = 3.0, 3.0
GTP = '/home/claude/work/dz/ground_truth.json'
GT = json.load(open(GTP)); PL = json.load(open('/home/claude/work/plan.json')); LX, LY = PL['launch']['x'], PL['launch']['y']
hm = heightmap()
H, W = hm.shape
free = (hm < 0.3).astype(np.uint8)
def px(x, y): return int(round((x-X0)/RES)), int(round((Y1-y)/RES))
poles = PL['poles']
wmask = np.zeros_like(free)
for a, c in PL['wires'] + PL['wires_down']:
    p, q = poles[a], poles[c]
    cv2.line(wmask, px(p['x']-LX, p['y']-LY), px(q['x']-LX, q['y']-LY), 1, int(2*WIRE_R/RES)+1)
free[wmask > 0] = 0
free[0, :] = free[-1, :] = free[:, 0] = free[:, -1] = 0
dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * RES      # metres to nearest obstacle / wire band
moved = []
for d in GT['drop_zones']:
    x, y = d['x'], d['y']; cx, cy = px(x, y)
    for rad in (15, 25, 40):
        r = int(rad/RES); y0, y1, x0, x1 = max(0, cy-r), min(H, cy+r+1), max(0, cx-r), min(W, cx+r+1)
        sub = dist[y0:y1, x0:x1]
        yy, xx = np.mgrid[y0:y1, x0:x1]
        dd = np.hypot(xx-cx, yy-cy)*RES
        ok = (sub >= CLEAR_R) & (dd <= rad)
        if ok.any(): break
    score = np.where(ok, dd - 0.3*np.minimum(sub, 6), 1e9)
    i = np.unravel_index(np.argmin(score), score.shape)
    nx, ny = X0 + xx[i]*RES, Y1 - yy[i]*RES
    d['planned_x'], d['planned_y'] = x, y
    d['x'], d['y'] = round(float(nx), 2), round(float(ny), 2)
    d['clearance_m'] = round(float(sub[i]), 2)
    d['wire_clearance_m'] = round(float(min(math.hypot(nx-(poles[a]['x']-LX + t*(poles[c]['x']-poles[a]['x'])), ny-(poles[a]['y']-LY + t*(poles[c]['y']-poles[a]['y'])))
                                         for a, c in PL['wires'] for t in np.linspace(0, 1, 30))), 2)
    moved.append((d['id'], round(float(dd[i]), 1), d['clearance_m'], d['wire_clearance_m']))
json.dump(GT, open(GTP, 'w'), ensure_ascii=False, indent=1)
for m in moved: print('D%d moved %.1f m  clear %.2f m  wire %.2f m' % m)
